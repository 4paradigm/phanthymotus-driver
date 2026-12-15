#!/usr/bin/env python3
"""Q5 遥操硬件无关测试（无需机器人、GPU、模型下载或 ROS）。

覆盖：
- TeleopForwarder：契约/代次/序列号/新鲜度准入、live 显式确认顺序、模式同步；
- Plugin：无新鲜反馈拒绝校准、shadow 只算不发、未校准拦截、stop 生命周期；
- ControlSink 集成：rebase 后首帧步长钳制、看门狗 hold 与升级。
直接运行：python3 test_teleop_control.py
"""
from __future__ import annotations

import json
import os
import sys
import threading
import time
import urllib.error

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)

from common.control import ControlSink  # noqa: E402
from common.teleop_contract import COMMAND_SCHEMA, TRACKING_FRAME  # noqa: E402
from q5_teleop_bridge import (  # noqa: E402
    LatestCommandBuffer,
    MAX_HANDLED_REQUESTS,
    TeleopForwarder,
    _allowed_from_dict,
    _wait_for_mcp_sync,
    build_source_authenticator,
    resolve_allowed_device_id,
)
from source_auth import SourceAuthenticator, sign_frame  # noqa: E402
import teleop_control  # noqa: E402
from teleop_control import Plugin  # noqa: E402

CLOCK = [1_000_000_000]


def fake_clock():
    return CLOCK[0]


def _arm_test_clock(plugin, now_ns=1_000_000_000):
    """给直连卡片注入约定 clock_id 与假单调时钟，帧时间对齐 CLOCK。"""
    CLOCK[0] = now_ns
    plugin._clock_id = "boot-1"
    plugin._clock = fake_clock
    plugin._mono_ns = fake_clock
    plugin._mono_ms = lambda: CLOCK[0] / 1e6
    plugin._wall_now_ms = lambda: CLOCK[0] / 1e6


class MockMcp:
    def __init__(self, card_mode=None):
        self.calls = []
        self._card_mode = card_mode

    def call_tool(self, name, arguments):
        self.calls.append((name, arguments.get("action")))
        if arguments.get("action") == "info":
            return {"ok": True, "mode": self._card_mode}
        return {"ok": True, "echo": arguments.get("action")}


class ScriptedMcp:
    def __init__(self, responses):
        self._responses = responses
        self.calls = []

    def call_tool(self, name, arguments):
        action = arguments.get("action")
        self.calls.append((name, action))
        return self._responses.get(action, {"ok": True})


class SequenceMcp(ScriptedMcp):
    """Per-action response queues for multi-step recovery tests."""

    def __init__(self, responses):
        super().__init__({})
        self._queues = {action: list(values) for action, values in responses.items()}

    def call_tool(self, name, arguments):
        action = arguments.get("action")
        self.calls.append((name, action))
        queue = self._queues.get(action)
        if queue:
            return queue.pop(0)
        return {"ok": True}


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


def make_operation(action, now, request_id="req-1"):
    return {
        "schema": COMMAND_SCHEMA, "kind": "operation",
        "instance_id": "vr_1", "device_id": "pico-device",
        "clock_id": "boot-1", "sequence": 100,
        "connection_epoch": 10, "space_epoch": 20,
        "received_monotonic_ns": now,
        "request_id": request_id, "action": action,
        "expires_monotonic_ns": now + 1_000_000_000,
    }


class MockClient:
    def __init__(self, fresh, joints=None):
        self._fresh = fresh
        self._joints = joints or {}

    def snapshot(self):
        return {"fresh": self._fresh, "joints": self._joints}


class LiveReadyClient(MockClient):
    """sensor_snapshot 报告 ACTIVE，让 q5_is_control_ready 判定就绪。"""

    def sensor_snapshot(self, _topic):
        return {"available": True, "fresh": True, "state": 4}


class _FakePreparer:
    """打桩厂商位置直控准备；可注入会抛错或阻塞的准备函数。"""

    def __init__(self, prepare=None):
        self._prepare_fn = prepare
        self.calls = 0

    def _prepare(self, cancel_event=None):
        self.calls += 1
        if self._prepare_fn is not None:
            try:
                return self._prepare_fn(cancel_event)
            except TypeError:
                return self._prepare_fn()
        return {"ok": True, "state": "active"}


def _live_async_plugin(preparer):
    # 生产只允许 shadow；测试用强制模式覆盖 live 内部路径。
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    LiveReadyClient(False))
    plugin._mode = "live"
    _arm_test_clock(plugin)
    plugin.begin_session()
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id="pico-device", pairing_secret=None,
        require_signature=False)
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = LiveReadyClient(True, joints)
    plugin._preparer = preparer
    plugin._router.publish = lambda positions: True
    # 桩记录 ACP completion 终态，隔离真实 HTTP（避免 worker 被网络阻塞判死锁）。
    plugin._completions = []
    plugin._notify_completion = (
        lambda aid, status, result, tool:
            plugin._completions.append((aid, status, result)))
    return plugin


def _wait_calib_state(plugin, target, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if plugin.info().get("calibration_state") == target:
            return True
        time.sleep(0.01)
    return plugin.info().get("calibration_state") == target


def _join_calib_worker(plugin, timeout=2.0):
    """有界超时 join 校准 worker；返回线程是否已结束。

    用 join 而非纯轮询状态，可暴露 worker 自死锁（线程永不结束），
    避免被轮询 timing 掩盖。
    """
    thread = plugin._calib_thread
    if thread is None:
        return True
    thread.join(timeout=timeout)
    return not thread.is_alive()


RESULTS = []


def check(name, fn):
    CLOCK[0] = 1_000_000_000  # 用例间隔离假时钟，避免上一个用例推进污染新鲜度判定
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
    # calibrate 已从 MCP 动作移除；首帧用 submit_frame 触发内部校准。
    assert "start" in actions and "submit_frame" in actions
    assert "calibrate" not in actions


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


# ---- Forwarder：乱序帧不得降低 replay 水位 ----
def t_out_of_order_does_not_lower_watermark():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(5, CLOCK[0]))
    before = len(mcp.calls)
    CLOCK[0] += 33_000_000
    r1 = fwd.handle_message(make_frame(4, CLOCK[0]))  # 乱序，必须忽略
    assert "ignored" in r1, r1
    CLOCK[0] += 33_000_000
    r2 = fwd.handle_message(make_frame(5, CLOCK[0]))  # 重放 5，仍必须忽略
    assert "ignored" in r2, r2
    assert len(mcp.calls) == before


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
    mcp = SequenceMcp({
        "start": [{"ok": True}],
        # G1 流程：未校准时帧仍送到卡片，由 X+A 建立基准；这里模拟卡片
        # 先返回 waiting，再在显式 calibrate 时返回 calibrated。
        "submit_frame": [
            {"ok": True, "state": "waiting_calibration"},
            {"ok": True, "state": "calibrated"},
        ],
    })
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_operation("begin", CLOCK[0]))
    assert ("teleop_control", "start") in mcp.calls
    CLOCK[0] += 33_000_000
    fwd.handle_message(make_frame(1, CLOCK[0]))
    assert not fwd.calibrated
    CLOCK[0] += 33_000_000
    fwd.handle_message(make_operation("calibrate", CLOCK[0], "req-2"))
    assert fwd.calibrated
    assert ("teleop_control", "submit_frame") in mcp.calls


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
    _arm_test_clock(plugin)
    plugin.begin_session()
    r = plugin.calibrate(make_frame(1, 1_000_000_000))
    assert r.get("code") == "JOINT_STATE_UNAVAILABLE"


# ---- Plugin：shadow 完整流程只算不发 ----
def t_shadow_flow():
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    MockClient(False))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    _arm_test_clock(plugin, 1_033_000_000)
    plugin.begin_session()
    calibrated = plugin.calibrate(make_frame(1, 1_000_000_000))
    assert calibrated.get("ok")
    # shadow 校准同步完成、不返回 action_id：x-completion 声明存在，
    # 但按 ACP 约定无 action_id 即不登记 pending，屏障直接放行。
    assert "action_id" not in calibrated
    r = plugin.submit_frame(make_frame(2, 1_033_000_000))
    assert r.get("published") is False
    assert set(r["arms"].keys()) == {"left", "right"}


# ---- Plugin：submit 返回值必须是可 JSON 序列化的原生类型 ----
def t_submit_response_serializable():
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    MockClient(False))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    _arm_test_clock(plugin, 1_033_000_000)
    plugin.begin_session()
    assert plugin.calibrate(make_frame(1, 1_000_000_000)).get("ok")
    r = plugin.submit_frame(make_frame(2, 1_033_000_000))
    assert r.get("ok") is True
    # MCP HTTP 层直接 json.dumps 返回体；numpy float64/bool_/int 会 500。
    json.dumps(r)
    assert isinstance(r["ik_solved"], bool)
    for arm in r["arms"].values():
        assert isinstance(arm["position_residual"], float)
        assert isinstance(arm["rotation_residual"], float)
        assert isinstance(arm["ik_solved"], bool)


# info 暴露最近一次 submit 的耗时/迭代/残差，用于区分 IK 慢还是目标不可达。
def t_info_exposes_last_submit():
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    MockClient(False))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    _arm_test_clock(plugin, 1_033_000_000)
    plugin.begin_session()
    assert plugin.calibrate(make_frame(1, 1_000_000_000)).get("ok")
    assert plugin.submit_frame(make_frame(2, 1_033_000_000)).get("ok")

    last = plugin.info()["last_submit"]
    assert isinstance(last["duration_ms"], float) and last["duration_ms"] >= 0
    assert isinstance(last["ik_solved"], bool)
    assert set(last["arms"]) == {"left", "right"}
    for arm in last["arms"].values():
        assert isinstance(arm["ik_iterations"], int)
        assert isinstance(arm["position_residual"], float)
        assert isinstance(arm["rotation_residual"], float)
        assert isinstance(arm["ik_solved"], bool)
        assert len(arm["joints_deg"]) == 7
    json.dumps(plugin.info())


# ---- Plugin：未校准拦截 ----
def t_not_calibrated():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(True))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    _arm_test_clock(plugin)
    plugin.begin_session()
    # calibrate 不是公开动作：首帧 submit_frame 在未校准时自动完成校准。
    r = plugin.submit_frame(make_frame(1, 1_000_000_000))
    assert r.get("ok") is True and plugin._calibrated is True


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


def _live_plugin_ready():
    """无 rclpy 下构造已校准、sink 已 rebase 的 live plugin。"""
    # 生产只允许 shadow；测试用强制模式覆盖 live 内部路径。
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    MockClient(False))
    plugin._mode = "live"
    _arm_test_clock(plugin)
    plugin.begin_session()  # 创建 ControlSink
    # 注入已配对、不强制签名的准入器，隔离 live fail-closed 配置要求。
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id="pico-device", pairing_secret=None,
        require_signature=False)
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    robot_poses = plugin._robot_anchor_poses(plugin._client.snapshot())
    plugin._mapping.calibrate(make_frame(1, 1_000_000_000), robot_poses)
    plugin._calibrated = True
    plugin._needs_calibration = False
    plugin._mapping_identity = ("pico-device", 10, 20)
    plugin._mapping_instance = "vr_1"
    plugin._sink.rebase([0.0] * 14)
    # mock 环境无 ROS 发布器：打桩 router 发布成功，隔离真实硬件路径。
    plugin._router.publish = lambda positions: True
    return plugin


# 看门狗 stand-down 不锁死，新鲜帧不被永久拦截
def t_recover_after_standdown():
    plugin = _live_plugin_ready()
    plugin._on_abort()  # 模拟升级
    assert plugin._escalated is True
    CLOCK[0] = 1_033_000_000
    r = plugin.submit_frame(make_frame(2, 1_033_000_000))
    assert r.get("code") != "ESCALATED", r


# IK 残差超差时拒绝下发
def t_ik_unsolved_rejected():
    class FakeArm:
        def __init__(self, names):
            self.names = names
            self.lower = np.array([-1.0] * 7)
            self.upper = np.array([1.0] * 7)

        def fk(self, q):
            return np.zeros(3), np.eye(3)

        def solve_ik(self, *args):
            return np.zeros(7), 0.5, 0.5, 80  # 残差超差

    plugin = _live_plugin_ready()
    plugin._arms = {
        "left": FakeArm(plugin._arms["left"].names),
        "right": FakeArm(plugin._arms["right"].names),
    }
    plugin._enabled = True
    plugin._gripped = True
    CLOCK[0] = 1_033_000_000
    frame = make_frame(2, 1_033_000_000)
    frame["left"]["grip"] = 1.0
    frame["right"]["grip"] = 1.0
    r = plugin.submit_frame(frame)
    assert r.get("ok") is True and r.get("published") is False, r
    assert r.get("reason") == "ik_unavailable", r
    assert plugin._enabled is False, "持有失效解时必须 hold"


# G1 同款：space/device/instance 代次变化立即失效映射，停止下发并要求重校准
def t_identity_change_requires_recalibration():
    plugin = _live_plugin_ready()
    plugin._enabled = True
    CLOCK[0] = 1_033_000_000
    changed = make_frame(2, 1_033_000_000)
    changed["space_epoch"] = 21
    r = plugin.submit_frame(changed)
    assert r.get("state") == "waiting_calibration", r
    assert plugin._calibrated is False
    assert plugin._needs_calibration is True
    assert plugin._enabled is False


# G1 同款：preview 必须先解算，双握把上升沿后才允许 live 下发
def t_live_requires_grip_preview():
    plugin = _live_plugin_ready()
    CLOCK[0] = 1_033_000_000
    first = make_frame(2, 1_033_000_000)
    first["left"]["grip"] = 1.0
    first["right"]["grip"] = 1.0
    r1 = plugin.submit_frame(first)
    assert r1.get("ok") is True and r1.get("published") is False, r1
    assert plugin._enabled is False
    CLOCK[0] = 1_066_000_000
    second = make_frame(3, 1_066_000_000)
    second["left"]["grip"] = 1.0
    second["right"]["grip"] = 1.0
    r2 = plugin.submit_frame(second)
    assert r2.get("ok") is True and r2.get("published") is True, r2
    assert plugin._enabled is True


# 失败 start 不推进会话
def t_failed_start():
    mcp = ScriptedMcp({"start": {"ok": False, "code": "X"}})
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    r = fwd.handle_input(make_frame(1, 1_000_000_000))
    assert fwd.started is False and r.get("ok") is False


# 失败 calibrate 不标记已校准
def t_failed_calibrate():
    mcp = ScriptedMcp(
        {"start": {"ok": True},
         "submit_frame": {"ok": False, "code": "JOINT_STATE_UNAVAILABLE"}})
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_input(make_frame(1, 1_000_000_000))
    assert fwd.started is True and fwd.calibrated is False


# 无 pending 输入时 calibrate 拒绝
def t_calibrate_no_pending():
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    try:
        fwd.handle_operation(make_operation("calibrate", 1_000_000_000))
        raise AssertionError("should reject")
    except ValueError:
        pass


# 同 request_id 重复投递不重跑
def t_operation_dedup():
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    op = make_operation("begin", 1_000_000_000)
    fwd.handle_operation(op)
    before = len(mcp.calls)
    fwd.handle_operation(op)
    assert len(mcp.calls) == before


# request_id 去重缓存有容量上限，长跑 bridge 不无限增长
def t_request_id_cache_bounded():
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    CLOCK[0] = 1_000_000_000
    for i in range(MAX_HANDLED_REQUESTS + 10):
        fwd.handle_operation(make_operation("begin", 1_000_000_000,
                                            f"req-{i}"))
    assert len(fwd._handled_requests) <= MAX_HANDLED_REQUESTS


# 越过有效期的 request_id 缓存被惰性清理，不再命中旧结果
def t_request_id_cache_expired_purged():
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    CLOCK[0] = 1_000_000_000
    fwd.handle_operation(make_operation("begin", 1_000_000_000, "req-old"))
    CLOCK[0] = 2_000_000_000  # 越过 operation 有效期
    assert fwd._cached_result("req-old") is None
    assert "req-old" not in fwd._handled_requests


# 未 begin 直接 calibrate 拒绝（生命周期绕过回归）
def t_calibrate_before_begin():
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    fwd.handle_input(make_frame(1, 1_000_000_000))  # 仅缓存 pending
    assert fwd.started is False
    try:
        fwd.handle_operation(
            make_operation("calibrate", 1_033_000_000, "req-9"))
        raise AssertionError("should reject")
    except ValueError:
        pass
    assert fwd.calibrated is False


# Bundle 生命周期 start() 无副作用；MCP action=start 才建立会话
def t_lifecycle_hook():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    lifecycle = plugin.start()  # start_all 调用，无副作用
    # 生命周期已启动必须报 ready，否则平台开启智能控制后仍认为卡片没启动。
    assert lifecycle.get("state") == "ready"
    assert lifecycle.get("session_started") is False
    assert plugin._started is False
    r = plugin.dispatch("start", {})  # 操作者 begin
    assert r.get("ok") and plugin._started is True


PAIRED_DEVICE = "paired-device-id"
PAIRING_SECRET = "test-pairing-secret"


# 非配对源 operation 被拒
def t_auth_unpaired_rejected():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    op = make_operation("begin", 1_000_000_000)
    op["device_id"] = "attacker"
    try:
        auth.admit(op)
        raise AssertionError("should reject")
    except ValueError:
        pass


# 未配置配对源 fail-closed
def t_auth_not_configured():
    auth = SourceAuthenticator(
        pairing_secret=PAIRING_SECRET, require_signature=False)
    try:
        auth.admit(make_frame(1, 1_000_000_000))
        raise AssertionError("should reject")
    except ValueError:
        pass


# live 缺签名被拒
def t_auth_missing_signature():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET)
    frame = make_frame(1, 1_000_000_000)
    frame["device_id"] = PAIRED_DEVICE
    try:
        auth.admit(frame)
        raise AssertionError("should reject")
    except ValueError:
        pass


# 签名错误被拒
def t_auth_bad_signature():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET)
    frame = make_frame(1, 1_000_000_000)
    frame["device_id"] = PAIRED_DEVICE
    frame["signature"] = "deadbeef"
    try:
        auth.admit(frame)
        raise AssertionError("should reject")
    except ValueError:
        pass


# 正确签名通过
def t_auth_signed_ok():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET)
    frame = make_frame(1, 1_000_000_000)
    frame["device_id"] = PAIRED_DEVICE
    auth.admit(sign_frame(PAIRING_SECRET, frame))


# Forwarder 集成：外来源无法建立会话、不触达卡片
def t_forwarder_foreign_source():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(
        mcp, explicit_mode="live", clock_id="boot-1",
        clock=fake_clock, source_auth=auth)
    op = make_operation("begin", 1_000_000_000)
    op["device_id"] = "attacker"
    try:
        fwd.handle_message(op)
        raise AssertionError("should reject")
    except ValueError:
        pass
    assert fwd.started is False and mcp.calls == []


# 从已解析 config 提取配对设备 id
def t_config_dict_extract():
    assert _allowed_from_dict(
        {"plugins": {"teleop_control": {"allowed_device_id": "abc"}}}) == "abc"
    assert _allowed_from_dict({}) is None
    assert _allowed_from_dict(
        {"plugins": {"teleop_control": {"allowed_device_id": "  "}}}) is None


# 环境变量优先于 config.yaml
def t_env_overrides_config():
    result = resolve_allowed_device_id(
        config_path="/nonexistent-path",
        env={"Q5_TELEOP_ALLOWED_DEVICE_ID": "from-env"})
    assert result == "from-env"


# config.yaml 回退路径（mock yaml，避免本地依赖 PyYAML）
def t_resolve_from_yaml():
    import tempfile
    import types
    fake_yaml = types.ModuleType("yaml")

    class _YamlError(Exception):
        pass

    fake_yaml.YAMLError = _YamlError
    fake_yaml.safe_load = lambda handle: {
        "plugins": {"teleop_control": {"allowed_device_id": "from-yaml"}}}
    saved = sys.modules.get("yaml")
    sys.modules["yaml"] = fake_yaml
    path = os.path.join(tempfile.gettempdir(), "q5_test_config.yaml")
    try:
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("plugins: {}")
        assert resolve_allowed_device_id(config_path=path, env={}) == "from-yaml"
    finally:
        sys.modules.pop("yaml", None)
        if saved is not None:
            sys.modules["yaml"] = saved


# 未认证 input 被拒后不得绑定实例或推进代次，合法帧随后仍能接入
def t_rejected_input_does_not_bind():
    CLOCK[0] = 1_000_000_000
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(
        mcp, clock_id="boot-1", clock=fake_clock, source_auth=auth)
    bad = make_frame(1, 1_000_000_000)
    bad["device_id"] = "attacker"
    try:
        fwd.handle_message(bad)
        raise AssertionError("should reject")
    except ValueError:
        pass
    assert fwd._instance_id is None and fwd._input_identity is None
    good = make_frame(1, 1_000_000_000)
    good["device_id"] = PAIRED_DEVICE
    fwd.handle_message(good)
    assert fwd._instance_id is not None


# 未认证 operation 被拒后不得绑定实例，合法 operation 随后仍能接入
def t_rejected_operation_does_not_bind():
    CLOCK[0] = 1_000_000_000
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(
        mcp, explicit_mode="live", clock_id="boot-1",
        clock=fake_clock, source_auth=auth)
    bad = make_operation("begin", 1_000_000_000, "req-bad")
    bad["device_id"] = "attacker"
    try:
        fwd.handle_message(bad)
        raise AssertionError("should reject")
    except ValueError:
        pass
    assert fwd._instance_id is None
    good = make_operation("begin", 1_000_000_000, "req-good")
    good["device_id"] = PAIRED_DEVICE
    fwd.handle_message(good)
    assert fwd._instance_id is not None


# 卡片直连 MCP：未配对源帧被卡片侧拦截，不触达 live 下发
def t_card_rejects_foreign_direct():
    plugin = _live_plugin_ready()
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    applied = []
    plugin._sink._apply = lambda values, gripper: applied.append(list(values))
    frames_before = plugin._frames
    frame = make_frame(2, 1_033_000_000)
    frame["device_id"] = "attacker"
    r = plugin.dispatch("submit_frame", {"frame": frame})
    assert r.get("ok") is False
    assert applied == []
    assert plugin._frames == frames_before


# 配对源帧通过卡片侧白名单（不误杀）
def t_card_paired_source_passes():
    plugin = _live_plugin_ready()
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=False)
    frame = make_frame(2, 1_033_000_000)
    frame["device_id"] = PAIRED_DEVICE
    plugin._check_source(frame)


# 直连 live：签名正确但已陈旧的帧被契约新鲜度拦截，不触达 sink/router
def t_direct_stale_signed_frame_rejected():
    plugin = _live_plugin_ready()
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET,
        require_signature=True)
    applied = []
    published = []
    plugin._sink._apply = lambda values, gripper: applied.append(list(values))
    plugin._router.publish = lambda positions: published.append(dict(positions))
    frame = make_frame(2, 1_000_000_000)
    frame["device_id"] = PAIRED_DEVICE
    signed = sign_frame(PAIRING_SECRET, frame)
    CLOCK[0] = 2_000_000_000  # 距接收已超 300ms 新鲜窗口
    r = plugin.dispatch("submit_frame", {"frame": signed})
    assert r.get("ok") is False
    assert "input_stale" in r.get("message", "")
    assert applied == [] and published == []


# 首次看门狗超时即回发当前关节位置 hold，不等升级回调；反馈陈旧时不臆造位置
def t_watchdog_hold_publishes_current_pose():
    plugin = _live_plugin_ready()
    hold = {n: 0.1 for n in plugin._joint_order}
    plugin._client = MockClient(True, hold)
    published = []
    plugin._router.publish = lambda positions: published.append(dict(positions))
    plugin._on_watchdog()
    assert plugin._watchdog_held is True
    assert len(published) == 1
    assert published[0] == hold  # hold 为当前真实反馈，而非延续上一条指令
    # 反馈不可用/陈旧时不臆造关节位置，仅保留 hold 标志等待升级回调
    plugin._client = MockClient(False, {})
    published.clear()
    plugin._on_watchdog()
    assert published == []


# G1 一致：mode=live 可直接构造，由 X+A/握把状态机而不由构造器 fail-closed
def t_live_mode_available():
    plugin = Plugin({"mode": "live"}, "", None, MockClient(False))
    assert plugin.info()["live_available"] is True
    assert plugin.info()["live_blocked_reason"] is None


# live 未配置配对源即 fail-closed：直连 MCP 帧被卡片拦截，不触达硬件
def t_live_unconfigured_rejects_direct():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    plugin._mode = "live"
    _arm_test_clock(plugin)
    plugin._source_auth = SourceAuthenticator(
        allowed_device_id=None, pairing_secret=None, require_signature=True)
    r = plugin.dispatch("submit_frame", {"frame": make_frame(1, 1_000_000_000)})
    assert r.get("ok") is False
    assert "not_configured" in r.get("message", "")


# bridge 注入 capture_wall_ms 传输注解后，已签名帧在卡片侧验签仍通过
def t_signed_frame_survives_stamp():
    auth = SourceAuthenticator(
        allowed_device_id=PAIRED_DEVICE, pairing_secret=PAIRING_SECRET)
    frame = make_frame(1, 1_000_000_000)
    frame["device_id"] = PAIRED_DEVICE
    signed = sign_frame(PAIRING_SECRET, frame)
    stamped = dict(signed)
    stamped["capture_wall_ms"] = 1_700_000_000_000
    auth.admit(stamped)


# 同身份下重复或回退的输入序列被卡片拦截（防重放）
def t_replay_sequence_rejected():
    plugin = _live_plugin_ready()
    CLOCK[0] = 1_066_000_000
    good = make_frame(2, 1_033_000_000)
    assert plugin.dispatch("submit_frame", {"frame": good}).get("ok") is True
    dup = make_frame(2, 1_066_000_000)
    r = plugin.dispatch("submit_frame", {"frame": dup})
    assert r.get("ok") is False and "old_input_sequence" in r.get("message", "")
    old = make_frame(1, 1_066_000_000)
    r = plugin.dispatch("submit_frame", {"frame": old})
    assert r.get("ok") is False and "old_input_sequence" in r.get("message", "")


# 认证捕获时刻（签名内 received_monotonic_ns，接收主机时钟）反推出的观测年龄超
# max_obs_age_ms 时被 sink 拒绝，不触达 apply/router；source 头显时钟不可比、不参与。
def t_stale_capture_observation_rejected():
    plugin = _live_plugin_ready()
    applied = []
    published = []
    plugin._sink._apply = lambda values, gripper: applied.append(list(values))
    plugin._router.publish = lambda positions: (
        published.append(dict(positions)) or True)
    CLOCK[0] = 1_300_000_000  # now 1300ms
    stale_frame = make_frame(2, 900_000_000)  # received 400ms 前
    stale_frame["source_monotonic_ns"] = 1  # 头显时钟任意值，不应参与观测年龄
    obs_ms = plugin._capture_wall_ms(stale_frame)
    message = {
        "schema": "motus.control/1", "mode": "joint_position",
        "dof": 14, "source": "teleop_control", "seq": 1,
        "stamp_ms": 1300, "obs_stamp_ms": obs_ms,
        "ttl_ms": 300, "values": [0.01] * 14,
    }
    outcome = plugin._sink.submit(message)
    assert outcome.applied is False
    assert "observation" in outcome.reason
    assert applied == [] and published == []


# 新鲜捕获画面（received≈now）在观测年龄窗口内放行到 router；obs 时间戳取自
# received 反推，与 source 头显时钟无关。
def t_fresh_capture_observation_published():
    plugin = _live_plugin_ready()
    published = []
    plugin._router.publish = lambda positions: (
        published.append(dict(positions)) or True)
    CLOCK[0] = 1_033_000_000
    fresh = make_frame(2, 1_033_000_000)
    fresh["source_monotonic_ns"] = 777_000_000  # 头显时钟，不影响 obs 映射
    fresh["left"]["grip"] = 1.0
    fresh["right"]["grip"] = 1.0
    plugin._gripped = True
    plugin._enabled = True
    expected_obs = plugin._capture_wall_ms(fresh)
    r = plugin.dispatch("submit_frame", {"frame": fresh})
    assert r.get("published") is True
    assert len(published) == 1
    assert expected_obs == int(1_033_000_000 / 1e6)


# 连接/空间代次回退被拦截
def t_old_generation_rejected():
    plugin = _live_plugin_ready()
    CLOCK[0] = 1_066_000_000
    good = make_frame(2, 1_033_000_000)
    assert plugin.dispatch("submit_frame", {"frame": good}).get("ok") is True
    rolled = make_frame(3, 1_066_000_000)
    rolled["connection_epoch"] = 9  # 基线 10，代次回退
    r = plugin.dispatch("submit_frame", {"frame": rolled})
    assert r.get("ok") is False and "old_input_generation" in r.get("message", "")


# info 暴露 control descriptor，供消费方发现关节顺序与限位契约
def t_info_exposes_descriptor():
    plugin = _live_plugin_ready()
    desc = plugin.info().get("descriptor")
    assert desc is not None and desc["dof"] == 14
    assert len(desc["joint_names"]) == 14


def t_tool_exposes_teleop_ports():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    tool = plugin.get_tool()
    assert tool["topic_in"] == [{
        "port_id": "command", "format": "data/teleop-cmd",
        "topic": "/teleop/command"}]
    assert tool["topic_out"] == [{
        "port_id": "state", "format": "data/teleop-state",
        "topic": "/teleop/state"}]
    info = plugin.info()
    assert info["topic_in"] == tool["topic_in"]
    assert info["topic_out"] == tool["topic_out"]
    # 与 G1 对齐的外壳：固定说明页 + 双臂资源 + input_topic 绑定字段
    guide = tool["configSchema"]["properties"]["usage_guide"]
    assert guide["default"] == "无需配置" and guide["scope"] == "instance"
    schema = tool["inputSchema"]
    assert schema["x-resource"] == ["arm_l", "arm_r"]
    assert "input_topic" in schema["properties"]
    assert schema["x-action-params"]["start"]["params"] == ["input_topic"]
    # 卡面动作集与 G1 对齐；calibrate/submit_frame 仅保留为 bridge 内部动作。
    assert schema["properties"]["action"]["enum"] == [
        "info", "config", "start", "stop", "record_start", "record_stop",
        "recordings", "inspect", "start_difference", "play", "action_status"]
    assert set(schema["x-action-params"]) == {
        "info", "config", "start", "stop", "record_start", "record_stop",
        "recordings", "inspect", "start_difference", "play", "action_status"}
    assert plugin.dispatch("config", {})["ok"] is True
    assert isinstance(plugin.dispatch("recordings", {})["recordings"], list)


def t_start_binding_input_topic():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    plugin.dispatch("start", {"input_topic": "/custom/cmd"})
    assert plugin._binding["command_topic"] == "/custom/cmd"
    info = plugin.info()
    assert info["binding"]["command_topic"] == "/custom/cmd"
    assert info["topic_in"][0]["topic"] == "/custom/cmd"
    plugin.stop()
    assert plugin._binding is None
    assert plugin.get_tool()["topic_in"][0]["topic"] == "/teleop/command"


# 与 G1 对齐：play 是长动作，声明异步 completion。
def t_play_declares_completion():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    schema = plugin.get_tool()["inputSchema"]
    completion = schema.get("x-completion")
    assert completion is not None, "play 异步回执必须在 schema 声明"
    assert completion["actions"] == ["play"]
    assert completion["timeout"] >= 600
    info = plugin.info()
    assert info["live_available"] is False
    assert info["live_blocked_reason"] == "shadow_mode"


# live 校准后台异步：立即返回 preparing，worker 收尾后才就绪并可提交帧。
# calibrate 是 bridge 内部动作、不声明 x-completion，因此不返回 action_id，
# 终态由 info.calibration_state 轮询。
def t_live_calibrate_async():
    preparer = _FakePreparer()
    plugin = _live_async_plugin(preparer)
    r = plugin.calibrate(make_frame(1, 1_000_000_000))
    assert r.get("ok") and r.get("state") == "preparing", r
    assert "action_id" not in r
    assert not plugin.info()["calibrated"]
    assert _join_calib_worker(plugin), "calibration worker deadlocked"
    assert _wait_calib_state(plugin, "ready")
    info = plugin.info()
    assert info["calibrated"] is True and info["calibration_state"] == "ready"
    assert preparer.calls == 1
    assert not plugin._completions
    CLOCK[0] = 1_033_000_000
    r2 = plugin.submit_frame(make_frame(2, 1_033_000_000))
    assert r2.get("ok"), r2


# 后台准备失败：落 failed 且不置就绪，info 暴露错误原因
# G1 同款：live 的首帧不自动校准，必须双握把松开并按住 X+A 1 秒
def t_live_xa_baseline():
    preparer = _FakePreparer()
    plugin = _live_async_plugin(preparer)
    CLOCK[0] = 1_100_000_000
    frame = make_frame(2, 1_100_000_000)
    frame["left"]["controls"] = {
        "buttons": {"x": {"available": True, "pressed": True}}}
    frame["right"]["controls"] = {
        "buttons": {"a": {"available": True, "pressed": True}}}
    plugin._buttons["confirm"] = (0, 1_050_000_000, False)
    r = plugin.submit_frame(frame)
    assert r.get("state") == "preparing", r
    assert _join_calib_worker(plugin)
    assert _wait_calib_state(plugin, "ready")
    assert plugin._calibrated is True
    assert preparer.calls == 1


def t_live_calibrate_failed():
    def boom():
        raise RuntimeError("prepare timed out")
    plugin = _live_async_plugin(_FakePreparer(boom))
    plugin.calibrate(make_frame(1, 1_000_000_000))
    assert _join_calib_worker(plugin), "calibration worker deadlocked"
    assert _wait_calib_state(plugin, "failed")
    info = plugin.info()
    assert info["calibrated"] is False
    assert info["calibration_error"]
    assert not plugin._completions


# 厂商准备阶段返回 PREPARE_CANCELLED：不得标 ready，也不得回 completed
def t_live_prepare_cancelled_not_ready():
    def cancelled(cancel_event=None):
        return {"ok": False, "code": "PREPARE_CANCELLED"}

    plugin = _live_async_plugin(_FakePreparer(cancelled))
    plugin.calibrate(make_frame(1, 1_000_000_000))
    assert _join_calib_worker(plugin), "calibration worker deadlocked"
    info = plugin.info()
    assert info["calibration_state"] == "failed"
    assert "calibration_cancelled" in (info["calibration_error"] or "")
    assert info["calibrated"] is False
    assert not plugin._completions


# preparing 中重复校准被去重，不另起 worker
def t_live_calibrate_busy():
    release = threading.Event()

    def slow_prepare():
        release.wait(timeout=2.0)
        return {"ok": True}

    plugin = _live_async_plugin(_FakePreparer(slow_prepare))
    r1 = plugin.calibrate(make_frame(1, 1_000_000_000))
    assert r1.get("state") == "preparing"
    CLOCK[0] = 1_033_000_000
    r2 = plugin.calibrate(make_frame(2, 1_033_000_000))
    assert r2.get("state") == "preparing"
    assert r2.get("reason") == "calibration_in_progress"
    release.set()
    assert _join_calib_worker(plugin), "calibration worker deadlocked"
    assert _wait_calib_state(plugin, "ready")


# 准备完成后、落基准前被取消：锁内取消分支不得自死锁，worker 能结束
def t_live_calib_cancelled_inside_lock():
    plugin = _live_async_plugin(_FakePreparer())

    def prepare_then_stop(cancel_event=None):
        # 模拟厂商准备刚返回、进入锁内基准标定前收到 stop。
        plugin._calib_stop.set()
        return {"ok": True}

    plugin._preparer._prepare = prepare_then_stop
    plugin.calibrate(make_frame(1, 1_000_000_000))
    assert _join_calib_worker(plugin), "calibration worker deadlocked in lock"
    info = plugin.info()
    assert info["calibration_state"] == "failed"
    assert info["calibration_error"] == "calibration_cancelled"
    assert not info["calibrated"]
    assert not plugin._completions


# stop 取消进行中的校准：worker 未退出前只能报 stopping，不能谎报 idle
def t_live_calibrate_stop_cancels():
    release = threading.Event()

    def slow_prepare():
        release.wait(timeout=2.0)
        return {"ok": True}

    plugin = _live_async_plugin(_FakePreparer(slow_prepare))
    plugin.calibrate(make_frame(1, 1_000_000_000))
    r = plugin.stop()
    assert r["state"] == "stopping", r
    info = plugin.info()
    assert info["calibration_state"] == "stopping"
    assert not info["calibrated"]
    # worker 退出后再 stop 才允许回到 idle
    release.set()
    assert _join_calib_worker(plugin), "calibration worker deadlocked"
    r2 = plugin.stop()
    assert r2["state"] == "idle", r2
    assert plugin.info()["calibration_state"] == "idle"


# 旧校准 worker 未退出时拒绝新 start；退出后旧 worker 不得把新会话标成 ready
def t_stale_calibration_cannot_mark_new_session_ready():
    release = threading.Event()

    def slow_prepare():
        release.wait(timeout=2.0)
        return {"ok": True}

    plugin = _live_async_plugin(_FakePreparer(slow_prepare))
    plugin.calibrate(make_frame(1, 1_000_000_000))
    r = plugin.begin_session()
    assert r.get("ok") is False, r
    assert r.get("code") == "CALIBRATION_STILL_STOPPING", r
    release.set()
    assert _join_calib_worker(plugin), "old calibration worker deadlocked"
    assert plugin.info()["calibrated"] is False
    # 旧 worker 的代次已失效，不能把当前会话标成 ready
    assert plugin.info()["calibration_state"] != "ready"
    # 旧 worker 退出后允许重新 start
    assert plugin.begin_session().get("ok") is True


# bridge：异步校准 preparing 不被误判 rejected，info 回写 ready 后才就绪
def t_bridge_async_calibrate_not_rejected():
    class _Script:
        def __init__(self):
            self.calls = 0

        def __call__(self, action):
            self.calls += 1
            if action == "start":
                return {"ok": True}
            if action == "submit_frame":
                return {"ok": True, "state": "preparing"}
            if action == "info":
                return {"ok": True, "calibrated": False,
                        "calibration_state": "preparing"}
            return {"ok": True}

    script = _Script()
    mcp = ScriptedMcp({})
    mcp.call_tool = lambda name, arguments: script(arguments.get("action"))
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                           clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_operation("begin", 1_000_000_000))
    fwd.handle_message(make_frame(1, 1_000_000_000))
    CLOCK[0] = 1_033_000_000
    fwd.handle_message(make_operation("calibrate", 1_033_000_000, "req-a"))
    assert fwd.started and not fwd.calibrated and fwd._calibrating
    fwd.sync_from_info({"ok": True, "calibrated": False,
                        "calibration_state": "preparing"})
    assert not fwd.calibrated
    fwd.sync_from_info({"ok": True, "calibrated": True,
                        "calibration_state": "ready"})
    assert fwd.calibrated and not fwd._calibrating


# shadow 自动校准进行中：后续帧不重复触发 calibrate
def t_bridge_auto_calibrate_debounced():
    mcp = MockMcp()

    def call_tool(name, arguments):
        mcp.calls.append((name, arguments.get("action")))
        if arguments.get("action") == "submit_frame":
            return {"ok": True, "state": "preparing"}
        if arguments.get("action") == "info":
            return {"ok": True, "mode": "shadow"}
        return {"ok": True}

    mcp.call_tool = call_tool
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, 1_000_000_000))
    first = sum(1 for _, a in mcp.calls if a == "submit_frame")
    assert first == 1
    CLOCK[0] = 1_033_000_000
    fwd.handle_message(make_frame(2, 1_033_000_000))
    second = sum(1 for _, a in mcp.calls if a == "submit_frame")
    assert second == 1
    assert not fwd.calibrated


# 输入帧只保留最新一帧；operation 保序不丢，避免 70Hz 输入在 MCP 超时下堆积。
def t_bridge_coalesces_latest_frames():
    commands = LatestCommandBuffer()
    commands.put({"kind": "input", "n": 1})
    commands.put({"kind": "input", "n": 2})
    commands.put({"kind": "operation", "n": "begin"})
    commands.put({"kind": "operation", "n": "calibrate"})
    commands.put({"kind": "input", "n": 4})
    assert commands.coalesced == 2

    assert commands.get()["n"] == "begin"
    assert commands.get()["n"] == "calibrate"
    assert commands.get()["n"] == 4
    commands.stop()
    assert commands.get() is None


# 卡片被外部 stop/start 后 submit 返回 NOT_STARTED：bridge 必须回退会话标志，
# 下一帧重新 start + calibrate，而不是永远卡在 NOT_STARTED。
def t_bridge_recovers_from_not_started():
    mcp = SequenceMcp({
        "start": [{"ok": True}, {"ok": True}],
        "submit_frame": [
            {"ok": True, "state": "calibrated"},
            {"ok": False, "code": "NOT_STARTED",
             "message": "请先 start 建立操作员会话"},
            {"ok": True, "state": "calibrated"},
        ],
    })
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, 1_000_000_000))
    assert fwd.started and fwd.calibrated

    CLOCK[0] = 1_010_000_000
    result = fwd.handle_message(make_frame(2, 1_010_000_000))
    assert result.get("code") == "NOT_STARTED"
    assert not fwd.started and not fwd.calibrated

    CLOCK[0] = 1_020_000_000
    fwd.handle_message(make_frame(3, 1_020_000_000))
    assert fwd.started and fwd.calibrated
    assert sum(1 for _, a in mcp.calls if a == "start") == 2
    assert sum(1 for _, a in mcp.calls if a == "submit_frame") == 3
    assert not any(a == "calibrate" for _, a in mcp.calls)


# 卡片会话还在但校准丢失：submit 返回 NOT_CALIBRATED，bridge 保留 started、
# 清掉 calibrated，下一帧只重跑 calibrate，不重复 start。
def t_bridge_recovers_from_not_calibrated():
    mcp = SequenceMcp({
        "start": [{"ok": True}],
        "submit_frame": [
            {"ok": True, "state": "calibrated"},
            {"ok": False, "code": "NOT_CALIBRATED",
             "message": "请先 calibrate 再 submit_frame"},
            {"ok": True, "state": "calibrated"},
        ],
    })
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, 1_000_000_000))
    assert fwd.started and fwd.calibrated

    CLOCK[0] = 1_010_000_000
    result = fwd.handle_message(make_frame(2, 1_010_000_000))
    assert result.get("code") == "NOT_CALIBRATED"
    assert fwd.started and not fwd.calibrated

    CLOCK[0] = 1_020_000_000
    fwd.handle_message(make_frame(3, 1_020_000_000))
    assert fwd.started and fwd.calibrated
    assert sum(1 for _, a in mcp.calls if a == "start") == 1
    assert sum(1 for _, a in mcp.calls if a == "submit_frame") == 3


# calibrate 自己返回 NOT_STARTED 时，started 也要回退，下一帧重新 start。
def t_bridge_calibrate_not_started_resets_session():
    mcp = SequenceMcp({
        "start": [{"ok": True}, {"ok": True}],
        "submit_frame": [
            {"ok": False, "code": "NOT_STARTED",
             "message": "请先 start 建立操作员会话"},
            {"ok": False, "code": "NOT_STARTED",
             "message": "请先 start 建立操作员会话"},
        ],
    })
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, 1_000_000_000))
    assert not fwd.started and not fwd.calibrated

    CLOCK[0] = 1_010_000_000
    fwd.handle_message(make_frame(2, 1_010_000_000))
    assert sum(1 for _, a in mcp.calls if a == "start") == 2


# 默认未配置的 shadow：不挂准入器，本地验证帧直达卡片，不被未配置准入挡掉
def t_bridge_shadow_unconfigured_passes():
    # 走真实默认配置解析路径：无环境变量、config 不存在/无 yaml → None。
    allowed = resolve_allowed_device_id(config_path="/nonexistent-path", env={})
    auth = build_source_authenticator(
        resolved_mode="shadow", allowed_device_id=allowed, pairing_secret=None)
    assert auth is None
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock, source_auth=auth)
    fwd.handle_message(make_frame(1, 1_000_000_000))
    actions = [a for _, a in mcp.calls]
    assert "start" in actions and "submit_frame" in actions
    assert "calibrate" not in actions


# G1 一致：live 未配置白名单/密钥时不挂 PICO 准入，帧可进入卡片状态机
def t_bridge_live_unconfigured_passes():
    auth = build_source_authenticator(
        resolved_mode="live", allowed_device_id=None, pairing_secret=None)
    assert auth is None
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, explicit_mode="live", clock_id="boot-1",
                          clock=fake_clock, source_auth=auth)
    r = fwd.handle_message(make_frame(1, 1_000_000_000))
    assert "waiting_begin" in r
    assert mcp.calls == []


# shadow 显式配置了白名单：仍挂准入，外来源被拒
def t_bridge_shadow_configured_attaches_auth():
    auth = build_source_authenticator(
        resolved_mode="shadow", allowed_device_id=PAIRED_DEVICE,
        pairing_secret=None)
    assert auth is not None
    mcp = ScriptedMcp({})
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock, source_auth=auth)
    bad = make_frame(1, 1_000_000_000)
    bad["device_id"] = "attacker"
    try:
        fwd.handle_message(bad)
        raise AssertionError("should reject")
    except ValueError:
        pass
    assert mcp.calls == []


class _FlakyForwarder:
    def __init__(self, fails):
        self.calls = 0
        self._fails = fails

    def sync_mode(self):
        self.calls += 1
        if self.calls <= self._fails:
            raise urllib.error.URLError("connection refused")
        return "shadow"


# MCP 启动未就绪时退避重试，恢复后完成模式同步
def t_mcp_retry_recovers():
    fwd = _FlakyForwarder(fails=2)
    assert _wait_for_mcp_sync(fwd, poll_s=0.0) == "shadow"
    assert fwd.calls == 3


CASES = [
    ("shadow 首帧自动 start+calibrate", t_shadow_first),
    ("第二帧 submit", t_shadow_submit),
    ("重复序列忽略", t_duplicate),
    ("乱序帧不降低 replay 水位", t_out_of_order_does_not_lower_watermark),
    ("clock 不匹配拒绝", t_clock_mismatch),
    ("过期帧拒绝", t_stale),
    ("live 输入不自动", t_live_waiting),
    ("live 显式确认", t_live_explicit),
    ("模式同步以卡片为准", t_sync_ok),
    ("模式不一致拒绝", t_sync_reject),
    ("无新鲜反馈拒绝校准", t_no_feedback),
    ("shadow 只算不发", t_shadow_flow),
    ("submit 返回可 JSON 序列化", t_submit_response_serializable),
    ("info 暴露 last_submit 指标", t_info_exposes_last_submit),
    ("未校准拦截", t_not_calibrated),
    ("stop 返回 idle", t_stop_idle),
    ("rebase 后首帧钳制", t_step_clamp),
    ("看门狗 hold 与升级", t_watchdog),
    ("stand-down 后可恢复", t_recover_after_standdown),
    ("IK 残差超差拒绝", t_ik_unsolved_rejected),
    ("identity 变化要求重校准", t_identity_change_requires_recalibration),
    ("双握把 preview 后才 live", t_live_requires_grip_preview),
    ("失败 start 不推进", t_failed_start),
    ("失败校准不推进", t_failed_calibrate),
    ("无输入校准拒绝", t_calibrate_no_pending),
    ("operation 重复去重", t_operation_dedup),
    ("request_id 缓存容量有界", t_request_id_cache_bounded),
    ("过期 request_id 缓存清理", t_request_id_cache_expired_purged),
    ("未 begin 校准拒绝", t_calibrate_before_begin),
    ("生命周期钩子无副作用", t_lifecycle_hook),
    ("非配对源拒绝", t_auth_unpaired_rejected),
    ("配对源未配置拒绝", t_auth_not_configured),
    ("live 缺签名拒绝", t_auth_missing_signature),
    ("签名错误拒绝", t_auth_bad_signature),
    ("正确签名通过", t_auth_signed_ok),
    ("外来源不触达卡片", t_forwarder_foreign_source),
    ("config 提取配对设备", t_config_dict_extract),
    ("环境变量优先于配置", t_env_overrides_config),
    ("config.yaml 回退读取", t_resolve_from_yaml),
    ("未认证 input 不绑定", t_rejected_input_does_not_bind),
    ("未认证 operation 不绑定", t_rejected_operation_does_not_bind),
    ("卡片拦截直连未配对帧", t_card_rejects_foreign_direct),
    ("配对源通过卡片白名单", t_card_paired_source_passes),
    ("陈旧签名帧直连被新鲜度拦截", t_direct_stale_signed_frame_rejected),
    ("首次看门狗即回发当前位置 hold", t_watchdog_hold_publishes_current_pose),
    ("可选签名未配置时拒绝直连", t_live_unconfigured_rejects_direct),
    ("签名帧越过时间戳注解仍通过", t_signed_frame_survives_stamp),
    ("重复/回退序列拦截", t_replay_sequence_rejected),
    ("代次回退拦截", t_old_generation_rejected),
    ("info 暴露 descriptor", t_info_exposes_descriptor),
    ("tool 声明 teleop 端口", t_tool_exposes_teleop_ports),
    ("play 声明 x-completion", t_play_declares_completion),
    ("陈旧捕获观测超龄被拒", t_stale_capture_observation_rejected),
    ("新鲜捕获观测放行", t_fresh_capture_observation_published),
    ("live 校准后台异步就绪", t_live_calibrate_async),
    ("live X+A 建立基准", t_live_xa_baseline),
    ("后台准备失败不落就绪", t_live_calibrate_failed),
    ("准备阶段取消不落就绪", t_live_prepare_cancelled_not_ready),
    ("校准中重复提交去重", t_live_calibrate_busy),
    ("锁内取消不死锁", t_live_calib_cancelled_inside_lock),
    ("stop 取消进行中校准", t_live_calibrate_stop_cancels),
    ("异步校准不被误判 rejected", t_bridge_async_calibrate_not_rejected),
    ("自动校准进行中不重复触发", t_bridge_auto_calibrate_debounced),
    ("bridge 最新帧合并与 operation 保序", t_bridge_coalesces_latest_frames),
    ("NOT_STARTED 后自动重建会话", t_bridge_recovers_from_not_started),
    ("NOT_CALIBRATED 后自动重校准", t_bridge_recovers_from_not_calibrated),
    ("校准 NOT_STARTED 回退会话", t_bridge_calibrate_not_started_resets_session),
    ("默认 shadow 未配置不挂准入", t_bridge_shadow_unconfigured_passes),
    ("live 未配置不挂 PICO 准入", t_bridge_live_unconfigured_passes),
    ("shadow 配白名单仍校验来源", t_bridge_shadow_configured_attaches_auth),
    ("live 模式可直接开启", t_live_mode_available),
    ("旧校准 worker 不能标新会话 ready", t_stale_calibration_cannot_mark_new_session_ready),
    ("MCP 启动重试恢复", t_mcp_retry_recovers),
    ("start 按 input_topic 建立话题绑定", t_start_binding_input_topic),
]

for name, fn in CASES:
    check(name, fn)

for name, ok, detail in RESULTS:
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
passed = sum(1 for _, ok, _ in RESULTS if ok)
print(f"\n{passed}/{len(RESULTS)} passed")
sys.exit(0 if passed == len(RESULTS) else 1)
