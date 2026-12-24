import asyncio
from collections import deque
from concurrent.futures import Future
from contextlib import asynccontextmanager
import math
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios import head_position
from rokae.helios.feedback import GROUPS
from rokae.helios.head_position import HeadPositionSession, HeliosHeadPosition, target_angles


STATE_URL = "ws://127.0.0.1:8888/ws"


class InexSocket:
    def __init__(self, *, mine=True, limit=90, estop=0, powered_mask=8,
                 bad_joint=None, reject_start=False, cancel=None, head_speed_deg_s=0,
                 lose_lease=None, notify_takeover=True, reject_drop_hold=False, halt_reply=None,
                 halt_stops=True, release_delay=0):
        self.frames = deque()
        self.commands = []
        self.positions = {name: [0.0] * len(joints) for name, joints in GROUPS.items()}
        self.mine, self.limit, self.estop = mine, limit, estop
        self.powered_mask, self.bad_joint = powered_mask, bad_joint
        self.reject_start, self.cancel = reject_start, cancel
        self.head_speed_deg_s = head_speed_deg_s
        self.lose_lease = lose_lease
        self.notify_takeover = notify_takeover
        self.pending_takeover = False
        self.reject_drop_hold = reject_drop_hold
        self.halt_reply = {"status": 0} if halt_reply is None else halt_reply
        self.halt_stops = halt_stops
        self.owner = None
        self.active = 0
        self.release_delay = release_delay
        self.release_reply = None
        self.release_budget = None

    async def close(self):
        pass

    async def send_json(self, request):
        method, params = request["method"], request["params"]
        self.commands.append((method, params))
        if method == "subscribe":
            return
        result = {}
        if method == "session/acquire":
            if self.mine and self.owner in (None, "self"):
                self.owner = "self"
            result = {"mine": self.owner == "self"}
        elif method == "session/release":
            self.owner = None
            if self.release_delay:
                self.release_reply = {"id": request["id"], "result": {}}
                return
        elif method == "session/heartbeat":
            result = {"ok": not (self.reject_drop_hold and not params["hold"])}
        elif method == "session/status":
            result = {"mine": self.owner == "self", "held": self.owner is not None}
        elif method == "robot/get_soft_limits":
            result = {"status": 0, "n": 2, "q_min_deg": [-self.limit, -30], "q_max_deg": [self.limit, 40]}
        elif method == "robot/start_movetojoint":
            if self.reject_start:
                result = {"status": 1}
            else:
                result = {"motion_active": 1}
                self.positions["head"] = list(map(math.radians, params["head"]))
                if self.cancel is not None:
                    self.active = 1
                    self.cancel.set()
                if self.lose_lease is not None:
                    self.owner = "other" if self.lose_lease == "taken" else None
                    self.active = 1
                    self.pending_takeover = self.notify_takeover
        elif method == "robot/halt":
            if self.halt_stops:
                self.active = 0
            result = self.halt_reply
        self.frames.appendleft({"id": request["id"], "result": result})
        if method == "session/heartbeat" and self.pending_takeover:
            self.frames.appendleft({"method": "session/control", "params": {"mine": False}})
            self.pending_takeover = False

    async def receive_json(self, timeout):
        if self.release_reply is not None:
            reply, self.release_reply = self.release_reply, None
            self.release_budget = timeout
            if timeout < self.release_delay:
                raise asyncio.TimeoutError()
            return reply
        if not self.frames:
            positions = {group: list(values) for group, values in self.positions.items()}
            if self.bad_joint is not None:
                positions["left_arm"][0] = self.bad_joint
            velocities = {group: [0.0] * len(values) for group, values in positions.items()}
            velocities["head"][0] = math.radians(self.head_speed_deg_s)
            planner = {name: {"planner_state": 0} for name in ("body", "left_arm", "right_arm")}
            self.frames.extend(
                {"method": topic, "params": values}
                for topic, values in (
                    (head_position.SYSTEM, {"powered_mask": self.powered_mask, "profile": 1, "state": 1}),
                    (head_position.PLAN, {"global_active": self.active, **planner}),
                    (head_position.ESTOP, {"estop_active": self.estop}),
                    (head_position.JOINT, {"pos": positions, "vel": velocities}),
                )
            )
        return self.frames.popleft()


async def run_session(socket, target, cancel=None):
    session = HeadPositionSession(socket)
    try:
        await session.acquire()
        return await session.move(target, cancel or threading.Event())
    finally:
        await session.release()


@pytest.mark.parametrize(("target", "angles"), [
    ("forward", (0, 0)), ("left", (45, 0)), ("right", (-45, 0)), ("up", (0, -20)), ("down", (0, 20)),
])
def test_helios_look_at_presets(target, angles):
    assert target_angles("look_at", {"target": target}) == angles


@pytest.mark.parametrize(("action", "args"), [
    ("move_pos", {"yaw": True}), ("move_pos", {"pitch": float("nan")}), ("move_pos", {"pitch": 41}),
    ("look_at", {"target": []}), ("look_at", {"target": "person"}),
])
def test_invalid_targets_are_rejected(action, args):
    with pytest.raises(ValueError):
        target_angles(action, args)


def test_head_ptp_uses_degrees_and_preserves_other_group_positions():
    socket = InexSocket()
    socket.positions["right_arm"][1] = math.radians(12)
    target = (-22, 16)
    assert asyncio.run(run_session(socket, target)) == pytest.approx(target)
    calls = dict(socket.commands)
    assert calls["session/acquire"]["force"] is False
    assert calls["robot/get_soft_limits"] == {"part": 3}
    request = calls["robot/start_movetojoint"]
    assert request["head"] == list(target)
    assert request["right_arm"][1] == pytest.approx(12)
    assert request["body"] == [0] * 4
    assert request["part"] == 3
    assert request["speed_scale"] == 0.5
    assert "robot/halt" not in calls
    assert socket.commands[-4:] == [("session/heartbeat", {"hold": False}), ("session/status", {}),
                                    ("session/release", {}), ("session/status", {})]


@pytest.mark.parametrize(("options", "error"), [
    ({"mine": False}, "控制权已被占用"), ({"limit": 10}, "超出 iNex"),
    ({"estop": 1}, "急停"), ({"powered_mask": 0}, "头部已上电"), ({"bad_joint": True}, "nonnumeric"),
    ({"head_speed_deg_s": 0.2}, "等待头部停稳"),
])
def test_preflight_failures_never_submit_motion(options, error):
    socket = InexSocket(**options)
    with pytest.raises((ValueError, RuntimeError), match=error):
        asyncio.run(run_session(socket, (15, 0)))
    commands = dict(socket.commands)
    assert "robot/start_movetojoint" not in commands
    assert "robot/halt" not in commands
    assert ("session/release" in commands) == options.get("mine", True)


def test_head_allows_the_same_feedback_age_as_the_arm(monkeypatch):
    session = HeadPositionSession(InexSocket())
    asyncio.run(session.acquire())
    session.feedback = {topic: (10, payload) for topic, (_, payload) in session.feedback.items()}
    clock = SimpleNamespace(monotonic=lambda: 11.25)
    monkeypatch.setattr(head_position, "time", clock)
    assert not session.is_moving()
    clock.monotonic = lambda: 11.51
    with pytest.raises(TimeoutError, match="反馈缺失或过期"):
        session.is_moving()


def test_rejected_start_does_not_stop_an_unrelated_move():
    socket = InexSocket(reject_start=True)
    with pytest.raises(RuntimeError, match="拒绝 robot/start_movetojoint"):
        asyncio.run(run_session(socket, (15, 0)))
    assert "robot/halt" not in dict(socket.commands)
    assert "session/release" in dict(socket.commands)


@pytest.mark.parametrize("halt_reply", [{"status": 0}, {}])
def test_cancellation_stops_submitted_move_before_releasing_control(halt_reply):
    cancel = threading.Event()
    socket = InexSocket(cancel=cancel, halt_reply=halt_reply)
    with pytest.raises(head_position.HeadCancelled, match="动作已取消"):
        asyncio.run(run_session(socket, (15, 0), cancel))
    assert [method for method, _ in socket.commands][-5:] == [
        "robot/halt", "session/heartbeat", "session/status", "session/release", "session/status",
    ]
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}


@pytest.mark.parametrize(("halt_options", "error"), [
    ({"halt_reply": {"status": 1}}, "拒绝 robot/halt"),
    ({"halt_reply": {}, "halt_stops": False}, "头部停稳未确认"),
])
def test_cancel_keeps_stop_failures_visible(monkeypatch, halt_options, error):
    monkeypatch.setattr(head_position, "STOP_CONFIRM_TIMEOUT", 0.05)
    cancel = threading.Event()
    socket = InexSocket(cancel=cancel, **halt_options)
    with pytest.raises(RuntimeError, match=error):
        asyncio.run(run_session(socket, (15, 0), cancel))
    assert socket.owner is None


def use_socket(monkeypatch, socket):
    @asynccontextmanager
    async def connect(**_):
        yield Mock(ws_connect=AsyncMock(return_value=socket))

    monkeypatch.setattr(head_position.aiohttp, "ClientSession", connect)


@pytest.mark.parametrize(("lease", "error"), [
    ("free", "已确认头部停稳并释放租约"), ("taken", "头部停稳未确认"),
])
def test_lost_lease_only_recovers_and_halts_when_unowned(lease, error, monkeypatch):
    socket = InexSocket(lose_lease=lease)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match=error):
        asyncio.run(card._execute((15, 0), threading.Event()))
    calls = [params for method, params in socket.commands if method == "session/acquire"]
    assert all(params["force"] is False for params in calls)
    if lease == "free":
        assert len(calls) == 2
        assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}
        assert socket.owner is None
    else:
        assert len(calls) == 1
        assert "robot/halt" not in dict(socket.commands)
        assert "session/release" not in dict(socket.commands)
        assert socket.owner == "other"


def test_heartbeat_detects_takeover_without_a_control_notification(monkeypatch):
    socket = InexSocket(lose_lease="taken", notify_takeover=False)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="未确认头部控制心跳.*头部停稳未确认"):
        asyncio.run(card._execute((15, 0), threading.Event()))
    assert socket.owner == "other"
    assert "robot/halt" not in dict(socket.commands)


@pytest.mark.parametrize("release_delay", [2.5, 13])
def test_completed_action_keeps_actual_angles_after_delayed_release(monkeypatch, release_delay):
    socket = InexSocket(release_delay=release_delay)
    use_socket(monkeypatch, socket)
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock(), completion=completion)
    card.start()
    reply = card.dispatch("move_pos", {"yaw": 15, "confirm_motion": True})
    card.response_sent(reply["action_id"])
    result = finished.result(timeout=2)
    assert result["state"] == "completed"
    assert result["actual_deg"] == pytest.approx({"yaw": 15, "pitch": 0})
    assert 11 < socket.release_budget <= head_position.LEASE_RELEASE_TIMEOUT_S
    if release_delay > head_position.LEASE_RELEASE_TIMEOUT_S:
        assert "session/release" in result["release_warning"]
    else:
        assert "release_warning" not in result


def test_cancel_reports_failure_when_lease_release_is_unconfirmed(monkeypatch):
    cancel = threading.Event()
    socket = InexSocket(cancel=cancel, release_delay=13)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="动作已取消.*session/release.*释放未确认"):
        asyncio.run(card._execute((15, 0), cancel))


def test_cleanup_failure_keeps_original_motion_error(monkeypatch):
    socket = InexSocket(reject_start=True, reject_drop_hold=True)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="拒绝 robot/start_movetojoint.*停止保持心跳失败"):
        asyncio.run(card._execute((15, 0), threading.Event()))
    assert socket.owner is None


def test_cleanup_checks_standstill_even_if_drop_hold_fails(monkeypatch):
    socket = InexSocket(reject_drop_hold=True)
    session = HeadPositionSession(socket)
    confirm = AsyncMock()
    monkeypatch.setattr(session, "confirm_standstill", confirm)

    async def release():
        await session.acquire()
        session.submitted = True
        await session.release()

    with pytest.raises(RuntimeError, match="停止保持心跳失败"):
        asyncio.run(release())
    confirm.assert_awaited_once()
    assert "session/release" in dict(socket.commands)


def test_card_dispatch_respects_confirmation_lifecycle_and_shared_gate(monkeypatch):
    gate = threading.Lock()
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(STATE_URL, motion_gate=gate, completion=completion)
    bundle = DriverBundle([card])
    execute = AsyncMock(return_value={"actual_deg": {"yaw": 8, "pitch": 0}})
    monkeypatch.setattr(card, "_execute", execute)
    schema = bundle.get_all_tools()[0]["inputSchema"]
    assert schema["properties"]["action"]["enum"] == ["move_pos", "look_at", "cancel", "status"]
    assert schema["x-completion"]["actions"] == ["move_pos", "look_at"]
    assert all(binding["action"] in schema["properties"]["action"]["enum"]
               for binding in schema["x-hooks"].values())
    assert schema["x-action-params"]["cancel"]["params"] == []
    assert schema["required"] == ["action"]
    for axis, low, high in (("yaw", -90, 90), ("pitch", -30, 40)):
        field = schema["properties"][axis]
        assert (field["minimum"], field["maximum"]) == (low, high)
        assert f"{low}° 至 {high}°" in field["description"]
    assert set(schema["x-resource"]) == {"head", "arm", "waist", "leg"}
    bundle.start_all()
    assert "error" in bundle.dispatch("head", {"action": "move_pos", "yaw": 8})
    with gate:
        assert "error" in bundle.dispatch("head", {"action": "look_at", "confirm_motion": True})
    execute.assert_not_called()
    accepted = bundle.dispatch("head", {"action": "move_pos", "yaw": 8, "confirm_motion": True})
    assert accepted["state"] == "running"
    execute.assert_not_called()
    bundle.action_response_sent(accepted["action_id"])
    result = finished.result(timeout=2)
    assert result == {"state": "completed", "action_id": str(accepted["action_id"]),
                      "target_deg": {"yaw": 8, "pitch": 0}, "actual_deg": {"yaw": 8, "pitch": 0}}
    assert bundle.dispatch("head", {"action": "status"})["last_result"] == result
    assert bundle.dispatch("head", {"action": "stop"}) == {"state": "idle"}
    assert "error" in bundle.dispatch("head", {"action": "look_at", "confirm_motion": True})


@pytest.mark.parametrize("stop_action", ["stop", "cancel"])
def test_stop_and_cancel_interrupt_an_admitted_action(monkeypatch, stop_action):
    gate = threading.Lock()
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(STATE_URL, motion_gate=gate, completion=completion)
    entered = threading.Event()

    async def execute(target, cancel):
        entered.set()
        assert await asyncio.to_thread(cancel.wait, 2)
        raise head_position.HeadCancelled("头部动作已取消")

    monkeypatch.setattr(card, "_execute", execute)
    card.start()
    reply = card.dispatch("move_pos", {"yaw": 8, "confirm_motion": True})
    card.response_sent(reply["action_id"])
    assert entered.wait(2)
    expected = "idle" if stop_action == "stop" else "cancelling"
    assert card.dispatch(stop_action, {}) == {"state": expected}
    assert finished.result(timeout=2)["state"] == "cancelled"
    assert not gate.locked()


def test_no_motion_if_mcp_admission_reply_is_not_written(monkeypatch):
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock(), completion=completion)
    execute = AsyncMock()
    monkeypatch.setattr(card, "_execute", execute)
    monkeypatch.setattr(head_position, "RESPONSE_WAIT_S", 0.02)
    card.start()
    reply = card.dispatch("look_at", {"confirm_motion": True})
    result = finished.result(timeout=2)
    assert result["action_id"] == reply["action_id"]
    assert result["state"] == "error"
    execute.assert_not_awaited()


def test_disabled_motion_keeps_form_available_without_admitting_an_action(monkeypatch):
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock(), motion_enabled=False)
    tls_context = Mock(side_effect=AssertionError("disabled card must not prepare an ACP session"))
    monkeypatch.setattr(head_position, "core_tls_context", tls_context)
    for action in ("start", "status", "info"):
        assert card.dispatch(action, {})["state"] == "unavailable"
    assert card.dispatch("move_pos", {"confirm_motion": True})["state"] == "unavailable"
    assert card.dispatch("look_at", {"confirm_motion": True})["state"] == "unavailable"
    assert card.dispatch("stop", {}) == {"state": "idle"}
    tls_context.assert_not_called()


def test_lifecycle_stop_returns_idle_while_motion_cleans_up(monkeypatch):
    card = HeliosHeadPosition(STATE_URL, motion_gate=threading.Lock())
    card.start()
    card.cancel = threading.Event()
    monkeypatch.setattr(head_position, "SHUTDOWN_TIMEOUT", 0.01)
    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert card.cancel.is_set()
    assert card.stop() == {"state": "idle"}


def test_completion_budget_includes_slow_release_and_acp_retries():
    timeout = head_position.RPC_TIMEOUT
    preflight = (head_position.CONNECT_TIMEOUT + head_position.SEND_TIMEOUT
                 + 2 * head_position.FEEDBACK_TIMEOUT + 5 * timeout)
    motion = head_position.MOVE_TIMEOUT + 2 * timeout + head_position.MOTION_POLL_TIMEOUT
    cleanup = (6 * timeout + head_position.STOP_CONFIRM_TIMEOUT + head_position.LEASE_RELEASE_TIMEOUT_S
               + head_position.CLOSE_TIMEOUT)
    acp = 3 * 3 + 2 * 0.3  # notify_core uses three attempts of 3 s with 0.3 s between attempts.
    assert head_position.COMPLETION_TIMEOUT > head_position.RESPONSE_WAIT_S + preflight + motion + cleanup + acp
