"""Helios four-axis waist: request validation, targets, job flow and the shared body session."""

import asyncio
import math
import queue
import struct
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from rokae.helios.inex_sdk_rpc import decode_plan_feedback
from rokae.helios.inex_sdk_worker import serve
from rokae.helios.joint_controller import ESTOP, JOINT, PLAN, SYSTEM, InexJointController, InexSession
from rokae.helios.joint_move import Feedback, LeaseReleaseUnconfirmed, MotionNotSubmitted
from rokae.helios.waist import HeliosWaist, waist_target

HOME = (-65.0, 130.0, -65.0, 0.0)
LIMITS = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))


def feedback(angles, state="idle", speed=0.0, motion_id=None, not_ready=None):
    return Feedback(1, time.monotonic(), tuple(angles), (speed,) * 4, state, motion_id, not_ready)


class FakeControl:
    """Moves straight to the target unless `running` holds it in motion."""

    def __init__(self, angles=HOME):
        self.angles = tuple(angles)
        self.calls = []
        self.running = threading.Event()
        self.move_error = None
        self.stop_error = None
        self.release_error = None

    def motion_artifacts(self):
        return []

    def acquire(self, side, *, ready=True):
        self.calls.append(("acquire", side, ready))

    def release(self, side):
        self.calls.append(("release", side))
        if self.release_error:
            raise self.release_error

    def ready_feedback(self, side):
        return feedback(self.angles)

    def soft_limits(self, side):
        return LIMITS

    def move(self, side, target, speed, cancel):
        self.calls.append(("move", tuple(target), speed))
        if self.move_error:
            raise self.move_error
        self.target = tuple(target)

    def completion_feedback(self, side):
        if self.running.is_set():
            return feedback(self.angles, "running", 5.0, "m")
        self.angles = self.target
        return feedback(self.angles, motion_id="m")

    def stop(self, side):
        self.calls.append(("stop",))
        if self.stop_error:
            raise self.stop_error

    def power(self, side, on):
        self.calls.append(("power", on))
        return feedback(self.angles)

    def probe(self, side, sample=None, error=None):
        if error is not None:
            raise error
        sample = sample if sample is not None else feedback(self.angles)
        snap = {"powered": True, "system_state": 1, "planner_state": 0,
                "global_active": 0, "estop": 0, "robot_mode": 3}
        owner = {"held": False, "mine": False, "owner_name": None, "owner_remote": None}
        return sample, snap, owner, LIMITS


@pytest.fixture
def rig():
    control = FakeControl()
    done = queue.Queue()
    card = HeliosWaist({}, controller=control, notify=lambda *args: done.put(args))
    card.start()

    def call(action, **args):
        reply = card.dispatch(action, args)
        card.response_sent(reply["action_id"])
        return reply

    def result():
        action_id, status, payload = done.get(timeout=5)
        return status, payload

    yield SimpleNamespace(card=card, control=control, call=call, result=result)
    card.stop()


# Validation -------------------------------------------------------------

@pytest.mark.parametrize("action,args,message", [
    ("move_waist_absolute", {"j1": -60}, "confirm_move"),
    ("move_waist_absolute", {"confirm_move": True}, "at least one of j1..j4"),
    ("move_waist_relative", {"j4": float("nan"), "confirm_move": True}, "finite"),
    ("set_leg_height", {"height": 101, "confirm_move": True}, "between 0 and 100"),
    ("rotate_waist_absolute", {"confirm_move": True}, "requires angle"),
    ("home_waist_yaw", {"speed": 4, "confirm_move": True}, "between 5 and 30"),
    ("home_waist_yaw", {"speed": 31, "confirm_move": True}, "between 5 and 30"),
    ("home_waist_yaw", {"speed": 10.0, "confirm_move": True}, "integer"),
    ("power_on", {}, "confirm_move"),
])
def test_invalid_requests_are_rejected_before_any_controller_call(rig, action, args, message):
    with pytest.raises(ValueError, match=message):
        rig.card.dispatch(action, args)
    assert rig.control.calls == []


def test_one_speed_field_defaults_to_ten_percent_and_hidden_fields_are_ignored(rig):
    # The canvas keeps fields from other actions; only this action's are read.
    rig.call("rotate_waist_relative", angle=20, j1=-10, height=50, confirm_move=True)
    assert rig.result()[0] == "completed"
    assert rig.control.calls[1] == ("move", (-65.0, 130.0, -65.0, 20.0), 10)


def test_unknown_action_is_left_to_the_runtime(rig):
    assert rig.card.dispatch("preset_speed", {}) is None


def test_schema_declares_shared_resources_speed_range_and_interrupt_hook(rig):
    schema = rig.card.get_tool()["inputSchema"]
    assert schema["x-resource"] == ["arm", "waist", "leg"]
    speed = schema["properties"]["speed"]
    assert (speed["minimum"], speed["maximum"], speed["default"]) == (5, 30, 10)
    assert "preset_speed" not in schema["properties"]
    # A barge-in fires only on_interrupt_all: without it the pending action is
    # marked cancelled while the body keeps moving.
    assert schema["x-hooks"]["on_interrupt_motion"]["action"] == "request_stop"
    assert schema["x-hooks"]["on_interrupt_all"]["action"] == "request_stop"
    # motion budget + acquire + stop + lease release must fit Agent Core's wait.
    assert schema["x-completion"]["timeout"] == rig.card.max_timeout + 100
    assert set(schema["x-completion"]["actions"]) == {
        "move_waist_absolute", "move_waist_relative", "set_leg_height", "home_leg_lift",
        "rotate_waist_absolute", "rotate_waist_relative", "home_waist_yaw", "power_on", "power_off"}


# Targets ---------------------------------------------------------------

@pytest.mark.parametrize("action,args,expected", [
    ("move_waist_absolute", {"j2": 120}, (-30, 120, -30, 10)),
    ("move_waist_relative", {"j1": 5, "j4": -10}, (-25, 125, -30, 0)),
    ("set_leg_height", {"height": 50}, (-32.5, 65, -32.5, 10)),
    ("home_leg_lift", {}, (-65, 130, -65, 10)),
    ("rotate_waist_absolute", {"angle": -90}, (-30, 125, -30, -90)),
    ("rotate_waist_relative", {"angle": 15}, (-30, 125, -30, 25)),
    ("home_waist_yaw", {}, (-30, 125, -30, 0)),
])
def test_targets_move_only_the_axes_each_action_owns(action, args, expected):
    target = waist_target(action, args, (-30, 125, -30, 10), (-65, 130, -65), (0, 0, 0))
    assert target == pytest.approx(expected)


def test_motion_timeout_scales_with_travel_and_speed_and_is_capped(rig):
    card = rig.card
    # nominal_speed_deg_s defaults to a conservative 10 deg/s until measured.
    assert card.motion_timeout(20, 10) == pytest.approx(10 + 2 * 20 / 1)
    assert card.motion_timeout(180, 30) == pytest.approx(10 + 2 * 180 / 3)
    assert card.motion_timeout(180, 5) == card.max_timeout


# Job flow --------------------------------------------------------------

def test_completed_move_reports_target_and_releases_the_session(rig):
    rig.call("set_leg_height", height=100, speed=30, confirm_move=True)
    status, payload = rig.result()
    assert status == "completed"
    assert payload["reason"] == "target_reached"
    assert payload["target_deg"] == [0, 0, 0, 0] and payload["speed_percent"] == 30
    assert rig.control.calls == [("acquire", "body", True), ("move", (0, 0, 0, 0), 30), ("release", "body")]


@pytest.mark.parametrize("action,args", [
    ("set_leg_height", {"height": 100}),
    ("power_on", {}),
])
def test_unacknowledged_release_after_success_keeps_the_action_completed(rig, action, args):
    # ms-1826: the vendor server can skip the session/release ack after a
    # successful motion or power change; that must not become an error.
    rig.control.release_error = LeaseReleaseUnconfirmed("iNex did not acknowledge session/release within 12 s")
    rig.call(action, confirm_move=True, **args)
    status, payload = rig.result()
    assert status == "completed"
    assert "session/release" in payload["release_warning"]
    assert rig.control.calls[-1] == ("release", "body")


def test_motion_that_settles_short_of_the_target_halts_and_is_an_error(rig, monkeypatch):
    # The controller reports idle and still, with a motion id, but the body never
    # reached the target: a motion that silently did not happen must not pass.
    monkeypatch.setattr("rokae.helios.waist.SETTLE_S", 0.1)
    rig.control.completion_feedback = lambda side: feedback(HOME, motion_id="m")
    rig.call("rotate_waist_relative", angle=15, confirm_move=True)
    status, payload = rig.result()
    assert status == "error"
    assert "stopped 15.00 deg from target" in payload["reason"]
    assert ("stop",) in rig.control.calls and rig.control.calls[-1] == ("release", "body")


def test_unconfirmed_release_of_a_lease_still_held_is_an_error(rig):
    rig.control.release_error = RuntimeError("cannot confirm iNex control lease was released")
    rig.call("set_leg_height", height=100, confirm_move=True)
    status, payload = rig.result()
    assert status == "error" and "cannot confirm" in payload["reason"]


@pytest.mark.parametrize("action,args,message", [
    ("move_waist_absolute", {"j1": 10}, "outside soft limits"),
    ("move_waist_relative", {"j4": 21}, "exceeds the 20 deg"),
    ("rotate_waist_absolute", {"angle": -181}, "outside soft limits"),
])
def test_unsafe_target_fails_without_motion(rig, action, args, message):
    rig.control.angles = (-65, 130, -65, 0)
    rig.call(action, confirm_move=True, **args)
    status, payload = rig.result()
    assert status == "error" and message in payload["reason"]
    assert [c[0] for c in rig.control.calls] == ["acquire", "release"]


def test_preset_travel_limit_applies_to_travel_not_endpoints(rig):
    rig.control.angles = (-65, 130, -65, -150)
    rig.call("rotate_waist_absolute", angle=60, confirm_move=True)
    status, payload = rig.result()
    assert status == "error" and "210.00 deg exceeds the 180 deg" in payload["reason"]


def test_target_already_reached_sends_no_motion(rig):
    rig.call("home_leg_lift", confirm_move=True)
    assert rig.result() == ("completed", {"reason": "already_at_target", "angles_deg": list(HOME)})
    assert not any(call[0] == "move" for call in rig.control.calls)


def test_request_stop_halts_clears_and_reports_cancelled(rig):
    rig.control.running.set()
    rig.call("rotate_waist_relative", angle=20, confirm_move=True)
    for _ in range(100):
        if any(call[0] == "move" for call in rig.control.calls):
            break
        time.sleep(0.01)
    assert rig.card.dispatch("request_stop", {})["state"] == "stopping"
    status, payload = rig.result()
    assert status == "cancelled"
    assert rig.control.calls[-2:] == [("stop",), ("release", "body")]
    assert rig.card.dispatch("request_stop", {}) == {"state": "idle", "reason": "no_active_motion"}


def test_unconfirmed_stop_after_a_failed_start_is_an_error(rig):
    rig.control.move_error = RuntimeError("start reply lost")
    rig.control.stop_error = RuntimeError("halt rejected")
    rig.control.angles = (-65, 130, -65, 10)
    rig.call("home_waist_yaw", confirm_move=True)
    status, payload = rig.result()
    assert status == "error"
    assert "start reply lost; stop not confirmed: halt rejected" in payload["reason"]
    assert rig.control.calls[-1] == ("release", "body")


def test_unsubmitted_motion_needs_no_stop(rig):
    rig.control.angles = (-65, 130, -65, 10)
    rig.control.move_error = MotionNotSubmitted("body is not powered")
    rig.call("home_waist_yaw", confirm_move=True)
    assert rig.result()[0] == "error"
    assert ("stop",) not in rig.control.calls


def test_only_one_action_at_a_time_and_power_is_not_interruptible(rig):
    gate = threading.Event()
    rig.control.power = lambda side, on: (gate.wait(5), feedback(HOME))[1]
    rig.call("power_on", speed=99, confirm_move=True)  # motion fields are ignored for power
    with pytest.raises(RuntimeError, match="another waist action is active"):
        rig.card.dispatch("home_waist_yaw", {"confirm_move": True})
    assert rig.card.dispatch("request_stop", {})["reason"] == "power actions cannot be interrupted"
    gate.set()
    assert rig.result() == ("completed", {"reason": "powered_on", "angles_deg": list(HOME)})
    assert rig.control.calls[0] == ("acquire", "body", False)


def test_lifecycle_stop_rejects_new_actions():
    card = HeliosWaist({}, controller=FakeControl(), notify=Mock())
    card.dispatch("stop", {})
    with pytest.raises(RuntimeError, match="stopped"):
        card.dispatch("home_waist_yaw", {"confirm_move": True})


def test_missing_backend_is_reported_not_crashed():
    card = HeliosWaist({}, controller=None)
    assert card.dispatch("start", {})["state"] == "unavailable"
    assert card.dispatch("status", {})["state"] == "unavailable"


# Shared session --------------------------------------------------------

def test_one_controller_refuses_a_second_part_while_a_session_is_held():
    control = InexJointController("ws://127.0.0.1:8888/ws")
    control._side = "body"
    with pytest.raises(RuntimeError, match="already in use by body"):
        control.acquire("left")


class BodySocket:
    def __init__(self, powered_mask=4, robot_mode=4):
        self.sent = []
        self.reply = None
        self.powered_mask = powered_mask
        self.robot_mode = robot_mode
        self.frames = []

    async def send_json(self, request):
        self.sent.append(request["method"])
        result = {"mine": True} if request["method"].startswith("session/") else {"status": 0}
        if request["method"] == "robot/get_soft_limits":
            result.update(n=4, q_min_deg=[lo for lo, _ in LIMITS], q_max_deg=[hi for _, hi in LIMITS])
        self.reply = {"id": request["id"], "result": result}

    async def receive_json(self, timeout):
        if self.reply is not None:
            reply, self.reply = self.reply, None
            return reply
        if not self.frames:
            self.frames = [
                (SYSTEM, {"state": 1 if self.powered_mask & 4 else 0, "powered_mask": self.powered_mask,
                          "robot_mode": self.robot_mode}),
                (PLAN, {"global_active": 0, "body": {"planner_state": 0}}),
                (ESTOP, {"estop_active": 0}),
                (JOINT, {"pos": {"waist": [math.radians(v) for v in HOME]}, "vel": {"waist": [0.0] * 4}}),
            ]
        method, params = self.frames.pop(0)
        return {"method": method, "params": params}


def body_session(**socket):
    session = InexSession("body")
    session.owned = True
    session.lease_renewed_at = time.monotonic()
    session.socket = BodySocket(**socket)
    return session


def test_body_session_reads_four_axes_power_bit_and_robot_mode():
    async def check():
        session = body_session(powered_mask=3, robot_mode=1)
        sample = await session.sample()
        assert sample.angles_deg == pytest.approx(HOME)
        assert session.snapshot["powered"] is False and session.snapshot["robot_mode"] == 1
        assert "waist is not powered" in sample.not_ready and "robot_mode=1" in sample.not_ready
        assert await session.soft_limits() == LIMITS

    asyncio.run(check())


def test_body_power_on_waits_for_the_powered_bit(monkeypatch):
    async def check():
        session = body_session(powered_mask=0)
        session.native = Mock()

        async def native(action, args, **_):
            assert (action, args) == ("power", (1,))
            session.socket.powered_mask = 4
            return {}

        session._native_command = AsyncMock(side_effect=native)
        await session.power(True)
        assert session.snapshot["powered"] is True

    asyncio.run(check())


def test_body_power_refuses_a_mode_that_forbids_body_motion():
    async def check():
        session = body_session(powered_mask=0, robot_mode=1)
        session.native = Mock()
        session._native_command = AsyncMock()
        with pytest.raises(RuntimeError, match="WholeBody/BodyOnly"):
            await session.power(True)
        session._native_command.assert_not_called()

    asyncio.run(check())


# Native worker ----------------------------------------------------------

WIRE = SimpleNamespace(FMT_MOTION_REP="<IIIII", FMT_WP_LOAD_REP="<II", FMT_PART="<I", FMT_HALT="<II",
                       FMT_START_WP="<II", FMT_JOINT_WP_ENTRY="<6d6d7dd", PLAN_MAX_WAYPOINTS=4,
                       FMT_CODE_REQ="<ii", FMT_CODE_REP="<i")


def worker(line, raw):
    client = Mock()
    client.connect.return_value = 0
    client.call_rpc.return_value = (0, raw)
    replies = []
    serve(client, WIRE, "body", [line], replies.append)
    return client.call_rpc.call_args and client.call_rpc.call_args.args, replies[1]


def test_worker_loads_body_axes_into_the_body_slots_of_part_zero():
    (service, request, _), reply = worker('["load", [[1, 2, 3, 4], 0.3]]', bytes(8))
    assert service == "robot/load_joint_waypoints" and reply == {"result": {}}
    assert struct.unpack_from("<II", request) == (0, 1)
    assert struct.unpack_from(WIRE.FMT_JOINT_WP_ENTRY, request, 8)[:6] == (1, 2, 3, 4, 0, 0)
    assert struct.unpack_from("<d", request, len(request) - 8) == (0.3,)


def test_worker_switches_body_power_group_and_rejects_arm_targets():
    (service, request, _), reply = worker('["power", [1]]', struct.pack("<i", 0))
    assert (service, request, reply) == ("robot/power_on", struct.pack("<ii", 0, 3), {"result": {}})
    _, reply = worker('["load", [[1, 2, 3, 4, 5, 6, 7], 0.1]]', bytes(8))
    assert "body target must have 4 axes" in reply["error"]


@pytest.mark.parametrize("sample_state,powered,not_ready,expected", [
    ("fault", False, "body is not powered (powered_mask=0)", "unpowered"),
    ("fault", True, "system is not READY (state=4)", "fault"),
    ("fault", True, "emergency stop is active (1)", "fault"),
    ("running", True, None, "running"),
    ("idle", True, None, "ready"),
    ("idle", True, "robot_mode=1 does not allow body motion; use WholeBody(3) or BodyOnly(4)", "not_ready"),
    ("paused", True, None, "ready"),
])
def test_status_state_follows_session_classifier(rig, sample_state, powered, not_ready, expected):
    # system_state=1 in every case, so the old local classifier (which only
    # looked at raw snapshot fields) would misreport the fault cases as ready.
    # The authoritative sample.state must win; an unpowered body is the one
    # fault that keeps the waist-specific "unpowered" label.
    sample = feedback(HOME, state=sample_state, not_ready=not_ready)
    rig.control.probe = lambda side: (sample, {"powered": powered, "system_state": 1,
                                                "planner_state": 0, "global_active": 0,
                                                "estop": 0, "robot_mode": 3},
                                       {"held": False}, LIMITS)
    assert rig.card.dispatch("status", {})["state"] == expected


def test_status_probe_failure_is_unavailable_not_an_exception(rig):
    rig.control.probe = lambda side: (_ for _ in ()).throw(TimeoutError("probe timeout"))
    result = rig.card.dispatch("status", {})
    assert result["state"] == "unavailable"
    assert "TimeoutError" in result["reason"]


def test_plan_status_decodes_the_body_slot():
    header = struct.pack("<QI4x", 9, 0)
    parts = [struct.pack("<6I2d", part, 0, state, 0, 0, total, 0, 0)
             for part, state, total in ((0, 2, 1), (3, 0, 0), (1, 0, 0), (2, 0, 0))]
    plan = decode_plan_feedback(header + b"".join(parts), "body")
    assert (plan.planner_state, plan.waypoint_total, plan.queue_is_cleared) == (2, 1, False)
