import asyncio
from collections import deque
from concurrent.futures import Future
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
import yaml

from common.vendor_runtime import DriverBundle
from rokae.helios import head_position, joint_controller
from rokae.helios.feedback import GROUPS
from rokae.helios.head_position import HeadPositionSession, HeliosHeadPosition, target_angles
from rokae.helios.joint_controller import InexJointController


STATE_URL = "ws://127.0.0.1:8888/ws"


class InexSocket:
    def __init__(self, *, mine=True, limit=90, estop=0, powered_mask=8, system_state=1, profile=1,
                 bad_joint=None, cancel=None, head_speed_deg_s=0, omit_velocities=False,
                 lose_lease=None, notify_takeover=True, reject_drop_hold=False, halt_reply=None,
                 halt_stops=True, release_delay=0, planner=None, after_halt_plan=None,
                 start_reply=None, status_timeouts=0, reject_renewal=False, takeover_during_halt=False):
        self.frames = deque()
        self.commands = []
        self.positions = {name: [0.0] * len(joints) for name, joints in GROUPS.items()}
        self.mine, self.limit, self.estop = mine, limit, estop
        self.powered_mask, self.profile, self.bad_joint = powered_mask, profile, bad_joint
        self.system_state = system_state
        self.cancel = cancel
        self.head_speed_deg_s = head_speed_deg_s
        self.omit_velocities = omit_velocities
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
        self.planner = ({name: {"planner_state": 0} for name in ("body", "left_arm", "right_arm")}
                        if planner is None else planner)
        self.after_halt_plan = after_halt_plan
        self.start_reply = start_reply
        self.started = False
        self.status_timeouts = status_timeouts
        self.reject_renewal = reject_renewal
        self.takeover_during_halt = takeover_during_halt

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
            rejected = self.started and self.reject_renewal if params["hold"] else self.reject_drop_hold
            result = {"ok": not rejected}
        elif method == "session/status":
            if self.started and self.status_timeouts:
                self.status_timeouts -= 1
                self.frames.appendleft(asyncio.TimeoutError())
                return
            result = {"mine": self.owner == "self"}
        elif method == "robot/get_soft_limits":
            result = {"status": 0, "n": 2, "q_min_deg": [-self.limit, -30], "q_max_deg": [self.limit, 40]}
        elif method == "robot/start_movetojoint":
            result = {"motion_active": 1} if self.start_reply is None else self.start_reply
            self.started = True
            if result.get("motion_active") != 0:
                self.positions["head"] = list(map(math.radians, params["head"]))
            if result.get("status") and result.get("motion_active") == 1:
                self.active = 1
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
            if self.after_halt_plan is not None:
                self.planner = self.after_halt_plan
            result = self.halt_reply
        self.frames.appendleft({"id": request["id"], "result": result})
        if method == "robot/halt" and self.takeover_during_halt:
            self.owner = "other"
            self.frames.appendleft({"method": "session/control", "params": {"mine": False}})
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
            system = {"powered_mask": self.powered_mask, "state": self.system_state}
            if self.profile is not None:
                system["profile"] = self.profile
            joints = {"pos": positions}
            if not self.omit_velocities:
                joints["vel"] = velocities
            self.frames.extend(
                {"method": topic, "params": values}
                for topic, values in (
                    (joint_controller.SYSTEM, system),
                    (joint_controller.PLAN, {"global_active": self.active, **self.planner}),
                    (joint_controller.ESTOP, {"estop_active": self.estop}),
                    (joint_controller.JOINT, joints),
                )
            )
        frame = self.frames.popleft()
        if isinstance(frame, Exception):
            raise frame
        return frame


async def run_session(socket, target, cancel=None):
    session = HeadPositionSession()
    session.socket = socket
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


@pytest.mark.parametrize(("action", "args", "angles"), [
    ("move_pos", {"yaw": 60}, (60, 0)),
    ("move_pos", {"yaw": 60, "pitch": None}, (60, 0)),
    ("move_pos", {"yaw": None, "pitch": -15}, (0, -15)),
    ("move_pos", {"yaw": None, "pitch": None}, (0, 0)),
    ("look_at", {}, (0, 0)),
    ("look_at", {"target": None}, (0, 0)),
])
def test_canvas_omitted_and_null_inputs_take_defaults(action, args, angles):
    assert target_angles(action, args) == angles


@pytest.mark.parametrize(("action", "args"), [
    ("move_pos", {"yaw": True}), ("move_pos", {"pitch": float("nan")}), ("move_pos", {"pitch": 41}),
    ("move_pos", {"pitch": False}), ("look_at", {"target": []}), ("look_at", {"target": "person"}),
    ("look_at", {"target": ""}),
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
    assert socket.commands[-3:] == [("session/heartbeat", {"hold": False}),
                                    ("session/release", {}), ("session/status", {})]


@pytest.mark.parametrize(("options", "error"), [
    ({"mine": False}, "control is already owned"), ({"limit": 10}, "exceed the iNex"),
    ({"estop": 1}, "emergency stop"), ({"estop": True}, "emergency stop"),
    ({"powered_mask": 0}, "head is not powered on"), ({"powered_mask": -1}, "head is not powered on"),
    ({"system_state": 3}, "controller is not ready"), ({"bad_joint": True}, "invalid iNex 7-axis data"),
    ({"profile": None}, "joint position mode"), ({"profile": 2}, "joint position mode"),
    ({"profile": True}, "joint position mode"),
    ({"head_speed_deg_s": 0.2}, "Wait for the head to come to a stop"), ({"omit_velocities": True}, "invalid iNex 2-axis data"),
    ({"planner": {"left_arm": {"planner_state": 2}}}, "planner is active"),
    ({"planner": {"right_arm": None}}, "planner fault or unknown state"),
    ({"planner": {"body": {"planner_state": 4}}}, "planner fault or unknown state"),
    ({"planner": {"global_active": None}}, "planner fault or unknown state"),
    ({"planner": {"head": {"planner_state": True}}}, "planner fault or unknown state"),
])
def test_preflight_failures_never_submit_motion(options, error):
    socket = InexSocket(**options)
    with pytest.raises((ValueError, RuntimeError), match=error):
        asyncio.run(run_session(socket, (15, 0)))
    commands = dict(socket.commands)
    assert "robot/start_movetojoint" not in commands
    assert "robot/halt" not in commands
    assert ("session/release" in commands) == options.get("mine", True)


@pytest.mark.parametrize(("planner", "estop"), [({}, 0), ({"head": {"planner_state": 0}}, False)])
def test_move_accepts_omitted_idle_planners(planner, estop):
    assert asyncio.run(run_session(InexSocket(planner=planner, estop=estop), (15, 0))) == pytest.approx((15, 0))


def test_head_allows_the_same_feedback_age_as_the_arm(monkeypatch):
    session = HeadPositionSession()
    session.socket = InexSocket()
    asyncio.run(session.acquire())
    session.messages = {topic: (10, payload) for topic, (_, payload) in session.messages.items()}
    clock = SimpleNamespace(monotonic=lambda: 11.25)
    monkeypatch.setattr(head_position, "time", clock)
    assert not session.is_moving()
    clock.monotonic = lambda: 11.51
    with pytest.raises(TimeoutError, match="feedback is missing or stale"):
        session.is_moving()


@pytest.mark.parametrize(("reply", "should_brake"), [
    ({"status": 1, "motion_active": 1}, True),
    ({"reject_reason": 1}, True),
    ({"error_code": 1, "motion_active": False}, True),
    ({"status": 1, "motion_active": 0}, False),
])
def test_start_rejection_brakes_unless_motion_is_explicitly_inactive(reply, should_brake, monkeypatch):
    socket = InexSocket(start_reply=reply)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="rejected robot/start_movetojoint") as raised:
        asyncio.run(card._execute((15, 0), threading.Event()))
    commands = dict(socket.commands)
    if should_brake:
        assert commands["robot/halt"] == {"part": 3, "brake_level": 0}
        assert "Head standstill confirmed" in str(raised.value)
    else:
        assert "robot/halt" not in commands
    assert "session/release" in commands


def test_preflight_failure_releases_lease_without_clearing_an_unrequested_hold(monkeypatch):
    socket = InexSocket(reject_drop_hold=True)
    monkeypatch.setattr(HeadPositionSession, "limits", AsyncMock(side_effect=RuntimeError("limits unavailable")))
    with pytest.raises(RuntimeError, match="^limits unavailable$"):
        asyncio.run(run_session(socket, (15, 0)))
    commands = dict(socket.commands)
    assert "session/release" in commands
    assert "session/heartbeat" not in commands


@pytest.mark.parametrize("halt_reply", [{"status": 0}, {}])
def test_cancellation_stops_submitted_move_before_releasing_control(halt_reply):
    cancel = threading.Event()
    socket = InexSocket(cancel=cancel, halt_reply=halt_reply)
    with pytest.raises(head_position.HeadCancelled, match="motion cancelled"):
        asyncio.run(run_session(socket, (15, 0), cancel))
    assert [method for method, _ in socket.commands][-4:] == [
        "robot/halt", "session/heartbeat", "session/release", "session/status",
    ]
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}


@pytest.mark.parametrize(("halt_options", "error"), [
    ({"halt_reply": {"status": 1}}, "rejected robot/halt"),
    ({"halt_reply": {}, "halt_stops": False}, "Head standstill unconfirmed"),
    ({"halt_stops": False, "release_delay": 13}, "Head standstill unconfirmed.*lease release unconfirmed"),
])
def test_cancel_keeps_stop_failures_visible(monkeypatch, halt_options, error):
    monkeypatch.setattr(head_position, "STOP_CONFIRM_TIMEOUT", 0.05)
    cancel = threading.Event()
    socket = InexSocket(cancel=cancel, **halt_options)
    with pytest.raises(RuntimeError, match=error):
        asyncio.run(run_session(socket, (15, 0), cancel))
    assert socket.owner is None


def use_socket(monkeypatch, socket):
    client = Mock(ws_connect=AsyncMock(return_value=socket), close=AsyncMock())
    monkeypatch.setattr(joint_controller.aiohttp, "ClientSession", Mock(return_value=client))


@pytest.mark.parametrize(("settings", "start_yaw", "goal", "travel_s", "offset", "completed"), [
    ({}, -90, 90, 23, 0, True),
    ({}, 0, 15, 23, 0, False),
    ({"max_motion_timeout_s": 22}, -90, 90, 23, 0, False),
    ({"nominal_speed_deg_s": 12.5}, -90, 90, 50, 0, True),
    ({"speed_percent": 25, "target_tolerance_deg": 0.75}, 0, 15, 1, 0.6, True),
    ({}, 0, 15, 1, 0.6, False),
])
def test_head_uses_travel_timeout_and_configured_arrival_settings(
    monkeypatch, settings, start_yaw, goal, travel_s, offset, completed,
):
    now = 100.0
    clock = SimpleNamespace(monotonic=lambda: now)
    monkeypatch.setattr(head_position, "time", clock)
    monkeypatch.setattr(joint_controller, "time", clock)

    class TravellingSocket(InexSocket):
        async def send_json(self, request):
            await super().send_json(request)
            if request["method"] == "robot/start_movetojoint":
                self.departed_at = now
                self.active = 1
                self.positions["head"][0] = math.radians(start_yaw)

        async def receive_json(self, timeout):
            nonlocal now
            now += 0.05
            if self.active and now - self.departed_at >= travel_s:
                self.active = 0
                self.positions["head"][0] = math.radians(goal - offset)
            return await super().receive_json(timeout)

    socket = TravellingSocket()
    socket.positions["head"][0] = math.radians(start_yaw)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock(),
                              config={"head": settings})
    action = card._execute((goal, 0), threading.Event())
    if completed:
        result = asyncio.run(action)
        assert result["actual_deg"] == pytest.approx({"yaw": goal - offset, "pitch": 0})
    else:
        with pytest.raises(RuntimeError, match="did not reach the target and settle in time"):
            asyncio.run(action)
    commands = dict(socket.commands)
    assert commands["robot/start_movetojoint"]["speed_scale"] == settings.get("speed_percent", 50) / 100
    assert ("robot/halt" not in commands) is completed
    assert socket.owner is None


@pytest.mark.parametrize(("field", "value"), [
    ("speed_percent", 51), ("speed_percent", True), ("speed_percent", 0),
    ("target_tolerance_deg", 1.01), ("target_tolerance_deg", float("nan")),
    ("nominal_speed_deg_s", 0), ("nominal_speed_deg_s", float("inf")),
    ("max_motion_timeout_s", 19), ("max_motion_timeout_s", 301),
])
def test_head_rejects_invalid_motion_settings(field, value):
    with pytest.raises(ValueError, match=rf"head\.{field}"):
        HeliosHeadPosition(None, motion_gate=threading.Lock(), config={"head": {field: value}})


@pytest.mark.parametrize(("field", "value", "error"), [
    ("estop", 1, "emergency stop"),
    ("powered_mask", 0, "head is not powered on"),
    ("system_state", 3, "controller is not ready"),
    ("profile", 2, "joint position mode"),
])
def test_fault_during_motion_names_cause_and_brakes(field, value, error):
    class FaultSocket(InexSocket):
        async def send_json(self, request):
            await super().send_json(request)
            if request["method"] == "robot/start_movetojoint":
                setattr(self, field, value)
                self.active = 1

    socket = FaultSocket()
    with pytest.raises(RuntimeError, match=error):
        asyncio.run(run_session(socket, (15, 0)))
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}
    assert socket.owner is None


@pytest.mark.parametrize("side", ["left", "body"])
def test_head_rejects_concurrent_waypoint_session_before_opening_socket(side, monkeypatch):
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "0")
    open_session = AsyncMock()
    monkeypatch.setattr(joint_controller.InexSession, "open", open_session)
    controller = InexJointController(STATE_URL)
    card = HeliosHeadPosition(controller, motion_gate=threading.Lock())
    controller.acquire(side)
    try:
        with pytest.raises(RuntimeError, match=f"iNex session already in use by {side}"):
            asyncio.run(card._execute((15, 0), threading.Event()))
        open_session.assert_awaited_once_with(STATE_URL, ready=True)
    finally:
        controller.release(side)


def test_waypoint_sessions_stay_excluded_through_head_cleanup(monkeypatch):
    monkeypatch.setenv("HELIOS_INEX_NATIVE_MOTION", "0")
    socket = InexSocket()
    use_socket(monkeypatch, socket)
    controller = InexJointController(STATE_URL)
    card = HeliosHeadPosition(controller, motion_gate=threading.Lock())
    open_session = joint_controller.InexSession.open
    release_head = HeadPositionSession.release

    async def open_selected(session, *args, **kwargs):
        if session.side == "head":
            await open_session(session, *args, **kwargs)

    async def release(session):
        for side in ("right", "body"):
            with pytest.raises(RuntimeError, match="iNex session already in use by head"):
                controller.acquire(side)
        return await release_head(session)

    monkeypatch.setattr(joint_controller.InexSession, "open", open_selected)
    monkeypatch.setattr(HeadPositionSession, "release", release)
    result = asyncio.run(card._execute((15, 0), threading.Event()))
    assert result["actual_deg"] == pytest.approx({"yaw": 15, "pitch": 0})
    controller.acquire("right")
    controller.release("right")


@pytest.mark.parametrize(("options", "error", "owner"), [
    ({"lose_lease": "free"}, "lease was lost", None),
    ({"lose_lease": "taken"}, "lease was lost", "other"),
    ({"lose_lease": "taken", "notify_takeover": False}, "cannot verify iNex control lease", "other"),
    ({"reject_renewal": True}, "cannot verify iNex control lease", None),
    ({"status_timeouts": 1}, "waiting for iNex session/status reply", None),
    ({"status_timeouts": 1, "takeover_during_halt": True}, "waiting for iNex session/status reply", "other"),
])
def test_submitted_head_move_brakes_without_reacquiring_lease(options, error, owner, monkeypatch):
    socket = InexSocket(**options)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match=f"{error}.*Head standstill confirmed"):
        asyncio.run(card._execute((15, 0), threading.Event()))
    methods = [method for method, _ in socket.commands]
    assert methods.count("session/acquire") == 1
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}
    assert ("session/release" in methods) == (owner is None and "lose_lease" not in options)
    assert socket.owner == owner


def test_repeated_status_timeouts_do_not_prevent_head_braking(monkeypatch):
    socket = InexSocket(status_timeouts=2)
    use_socket(monkeypatch, socket)
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="waiting for iNex session/status reply.*Head control lease release unconfirmed"):
        asyncio.run(card._execute((15, 0), threading.Event()))
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}
    assert [method for method, _ in socket.commands].count("session/acquire") == 1


@pytest.mark.parametrize(("planner", "error"), [
    ({"left_arm": {"planner_state": 2}, "head": {"planner_state": 0}}, "Head standstill confirmed"),
    ({"left_arm": {"planner_state": 2}}, "Head standstill unconfirmed"),
    ({"head": {"planner_state": 2}}, "Head standstill unconfirmed"),
])
def test_standstill_uses_head_planner_during_other_motion(planner, error, monkeypatch):
    socket = InexSocket(lose_lease="taken", after_halt_plan={"global_active": 1, **planner})
    use_socket(monkeypatch, socket)
    monkeypatch.setattr(head_position, "STOP_CONFIRM_TIMEOUT", 0.05)
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match=f"lease was lost.*{error}"):
        asyncio.run(card._execute((15, 0), threading.Event()))


@pytest.mark.parametrize("reply", [{}, {"status": "0"}, {"motion_active": True}])
def test_ambiguous_start_reply_brakes_submitted_head_move(reply):
    socket = InexSocket(start_reply=reply)
    with pytest.raises(RuntimeError):
        asyncio.run(run_session(socket, (15, 0)))
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}


@pytest.mark.parametrize("release_delay", [2.5, 13])
def test_completed_action_keeps_actual_angles_after_delayed_release(monkeypatch, release_delay):
    socket = InexSocket(release_delay=release_delay)
    use_socket(monkeypatch, socket)
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock(), completion=completion)
    card.start()
    reply = card.dispatch("move_pos", {"yaw": 15, "confirm_motion": True})
    card.response_sent(reply["action_id"])
    result = finished.result(timeout=2)
    assert result["state"] == "completed"
    assert result["actual_deg"] == pytest.approx({"yaw": 15, "pitch": 0})
    assert 11 < socket.release_budget <= joint_controller.LEASE_RELEASE_TIMEOUT_S
    if release_delay > joint_controller.LEASE_RELEASE_TIMEOUT_S:
        assert "session/release" in result["release_warning"]
    else:
        assert "release_warning" not in result


def test_cancel_keeps_cancelled_result_when_only_lease_release_is_unconfirmed(monkeypatch):
    socket = InexSocket(release_delay=13)
    use_socket(monkeypatch, socket)
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock(), completion=completion)
    card.start()
    reply = card.dispatch("move_pos", {"yaw": 15, "confirm_motion": True})
    socket.cancel = card.cancel
    card.response_sent(reply["action_id"])
    result = finished.result(timeout=2)
    assert result["state"] == "cancelled"
    assert result["action_id"] == reply["action_id"]
    assert "session/release" in result["release_warning"]
    assert dict(socket.commands)["robot/halt"] == {"part": 3, "brake_level": 0}


def test_cleanup_failure_keeps_original_motion_error(monkeypatch):
    socket = InexSocket(start_reply={"status": 1}, reject_drop_hold=True)
    use_socket(monkeypatch, socket)
    controller = InexJointController(STATE_URL)
    card = HeliosHeadPosition(controller, motion_gate=threading.Lock())
    with pytest.raises(RuntimeError, match="rejected robot/start_movetojoint.*Failed to clear the head motion hold"):
        asyncio.run(card._execute((15, 0), threading.Event()))
    assert socket.owner is None
    with controller.reserve_head() as url:
        assert url == STATE_URL


def test_cleanup_checks_standstill_even_if_drop_hold_fails(monkeypatch):
    socket = InexSocket(reject_drop_hold=True)
    session = HeadPositionSession()
    session.socket = socket
    confirm = AsyncMock()
    monkeypatch.setattr(session, "confirm_standstill", confirm)

    async def release():
        await session.acquire()
        await session.renew_lease(hold=True)
        session.hold_requested = True
        session.submitted = True
        await session.release()

    with pytest.raises(RuntimeError, match="Failed to clear the head motion hold"):
        asyncio.run(release())
    confirm.assert_awaited_once()
    assert "session/release" in dict(socket.commands)


def test_card_dispatch_respects_confirmation_lifecycle_and_shared_gate(monkeypatch):
    gate = threading.Lock()
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=gate, completion=completion)
    bundle = DriverBundle([card])
    execute = AsyncMock(return_value={"actual_deg": {"yaw": 8, "pitch": 0}})
    monkeypatch.setattr(card, "_execute", execute)
    schema = bundle.get_all_tools()[0]["inputSchema"]
    assert card.dispatch("info", {}) == bundle.get_all_tools()[0]
    assert card.get_tool()["description"] == "Helios-2.1 two-axis head position control"
    assert card.dispatch("unsupported", {}) is None
    assert schema["properties"]["action"]["enum"] == ["move_pos", "look_at", "cancel", "status"]
    assert schema["x-completion"]["actions"] == ["move_pos", "look_at"]
    assert all(binding["action"] in schema["properties"]["action"]["enum"]
               for binding in schema["x-hooks"].values())
    assert schema["x-action-params"]["cancel"]["params"] == []
    assert schema["x-action-params"]["look_at"]["description"] == "Look in a preset direction"
    assert schema["required"] == ["action"]
    assert "allOf" not in schema
    assert schema["properties"]["confirm_motion"]["type"] == "boolean"
    assert "const" not in schema["properties"]["confirm_motion"]
    assert all(schema["x-action-params"][action]["required"] == ["confirm_motion"]
               for action in ("move_pos", "look_at"))
    for axis, low, high in (("yaw", -90, 90), ("pitch", -30, 40)):
        field = schema["properties"][axis]
        assert (field["minimum"], field["maximum"]) == (low, high)
        assert f"{low}° to {high}°" in field["description"]
    assert set(schema["x-resource"]) == {"head", "arm", "waist", "leg"}
    bundle.start_all()
    with pytest.raises(ValueError, match="confirm_motion=true"):
        bundle.dispatch("head", {"action": "move_pos", "yaw": 8})
    with pytest.raises(ValueError, match="confirm_motion=true"):
        bundle.dispatch("head", {"action": "move_pos", "yaw": 8, "confirm_motion": False})
    with pytest.raises(ValueError, match="pitch"):
        bundle.dispatch("head", {"action": "move_pos", "pitch": 41, "confirm_motion": True})
    with gate:
        with pytest.raises(RuntimeError, match="running another motion"):
            bundle.dispatch("head", {"action": "look_at", "confirm_motion": True})
    execute.assert_not_called()
    accepted = bundle.dispatch("head", {"action": "move_pos", "yaw": 8, "pitch": None, "confirm_motion": True})
    assert accepted["state"] == "running"
    assert accepted["action_id"].startswith("helios-head-")
    execute.assert_not_called()
    bundle.action_response_sent(accepted["action_id"])
    result = finished.result(timeout=2)
    assert result == {"state": "completed", "action_id": str(accepted["action_id"]),
                      "target_deg": {"yaw": 8, "pitch": 0}, "actual_deg": {"yaw": 8, "pitch": 0}}
    assert bundle.dispatch("head", {"action": "status"})["last_result"] == result
    assert bundle.dispatch("head", {"action": "stop"}) == {"state": "idle"}
    with pytest.raises(RuntimeError, match="head card is stopped"):
        bundle.dispatch("head", {"action": "look_at", "confirm_motion": True})


@pytest.mark.parametrize("stop_action", ["stop", "cancel"])
def test_stop_and_cancel_interrupt_an_admitted_action(monkeypatch, stop_action):
    gate = threading.Lock()
    finished = Future()

    async def completion(result):
        finished.set_result(result)

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=gate, completion=completion)
    entered = threading.Event()

    async def execute(target, cancel):
        entered.set()
        assert await asyncio.to_thread(cancel.wait, 2)
        raise head_position.HeadCancelled("Head motion cancelled")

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

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock(), completion=completion)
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
    card = HeliosHeadPosition(None, motion_gate=threading.Lock())
    assert "motion disabled" in card.get_tool()["description"]
    tls_context = Mock(side_effect=AssertionError("disabled card must not prepare an ACP session"))
    monkeypatch.setattr(head_position, "core_tls_context", tls_context)
    assert card.dispatch("info", {})["name"] == "head"
    for action in ("start", "status"):
        assert card.dispatch(action, {})["state"] == "unavailable"
    for action in ("move_pos", "look_at"):
        with pytest.raises(RuntimeError, match="HELIOS_JOINT_MOVE_ENABLED=0"):
            card.dispatch(action, {"confirm_motion": True})
    assert card.dispatch("stop", {}) == {"state": "idle"}
    tls_context.assert_not_called()


def test_invalid_completion_endpoint_reports_an_english_error(monkeypatch):
    monkeypatch.setenv("AGENT_CORE_URL", "http://localhost:15678")
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    card.start()
    with pytest.raises(ValueError, match="AGENT_CORE_URL must be a valid HTTPS URL"):
        card.dispatch("look_at", {"confirm_motion": True})
    assert card.cancel is None


def test_lifecycle_stop_returns_idle_and_respects_an_expired_shutdown_deadline():
    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock())
    card.start()
    card.cancel = threading.Event()
    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert card.cancel.is_set()
    assert not card.wait_for_shutdown(time.monotonic())


def test_shutdown_stops_other_cards_and_awaits_head_completion(monkeypatch):
    motion_started = threading.Event()
    sibling_stopped = threading.Event()
    delivery_started = threading.Event()
    allow_delivery = threading.Event()
    finished = Future()
    socket = InexSocket(halt_reply={})
    send_json = socket.send_json

    async def track_start(request):
        await send_json(request)
        if request["method"] == "robot/start_movetojoint":
            socket.active = 1
            motion_started.set()

    monkeypatch.setattr(socket, "send_json", track_start)
    use_socket(monkeypatch, socket)

    async def completion(result):
        delivery_started.set()
        assert await asyncio.to_thread(allow_delivery.wait, 2)
        finished.set_result(result)

    card = HeliosHeadPosition(InexJointController(STATE_URL), motion_gate=threading.Lock(), completion=completion)

    def stop_sibling():
        assert not card.enabled
        sibling_stopped.set()

    bundle = DriverBundle([SimpleNamespace(stop=stop_sibling), card])
    card.start()
    reply = card.dispatch("move_pos", {"yaw": 8, "confirm_motion": True})
    card.response_sent(reply["action_id"])
    try:
        assert motion_started.wait(2)
        deadline = time.monotonic() + 2
        bundle.stop_all()
        assert sibling_stopped.is_set()
        assert delivery_started.wait(2)
        assert socket.active == 0
        assert socket.owner is None
        assert socket.commands[-4:] == [
            ("robot/halt", {"part": 3, "brake_level": 0}),
            ("session/heartbeat", {"hold": False}),
            ("session/release", {}),
            ("session/status", {}),
        ]
        assert card.cancel is None
        assert not card.motion_gate.locked()
        assert not card.wait_for_shutdown(time.monotonic())
    finally:
        card.stop()
        allow_delivery.set()
    assert card.wait_for_shutdown(deadline)
    assert finished.result(timeout=0)["state"] == "cancelled"


@pytest.mark.parametrize("overrides", [{}, {"max_motion_timeout_s": 300}])
def test_head_time_budgets_cover_delayed_release(overrides):
    config_path = Path(head_position.__file__).with_name("config.yaml")
    config = yaml.safe_load(config_path.read_text())
    defaults = HeliosHeadPosition(None, motion_gate=threading.Lock())
    assert config["head"] == vars(defaults.motion_settings)
    config["head"].update(overrides)
    card = HeliosHeadPosition(None, motion_gate=threading.Lock(), config=config)
    send = HeadPositionSession.rpc_send_timeout_s
    timeout = send + HeadPositionSession.rpc_reply_timeout_s
    preflight = (joint_controller.CONNECT_TIMEOUT_S + send + 2 * joint_controller.FEEDBACK_TIMEOUT_S
                 + 5 * timeout)
    observe_cancel = max(2 * timeout, head_position.MOTION_POLL_TIMEOUT)
    cleanup = (3 * timeout + head_position.STOP_CONFIRM_TIMEOUT + joint_controller.LEASE_RELEASE_TIMEOUT_S
               + send + joint_controller.SOCKET_CLOSE_TIMEOUT_S)
    acp = 3 * 3 + 2 * 0.3  # notify_core uses three attempts of 3 s with 0.3 s between attempts.
    total = head_position.RESPONSE_WAIT_S + preflight + card.motion_settings.max_motion_timeout_s + observe_cancel + cleanup + acp
    assert card.get_tool()["inputSchema"]["x-completion"]["timeout"] > total
    service_file = Path(head_position.__file__).parent / "deploy" / "service.yml"
    grace = yaml.safe_load(service_file.read_text())["rokae-helios"]["stop_grace_period"]
    assert observe_cancel + cleanup < head_position.SHUTDOWN_TIMEOUT < float(grace.removesuffix("s"))
