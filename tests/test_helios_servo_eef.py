import asyncio
from importlib.util import module_from_spec, spec_from_file_location
import json
import math
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from common import logsafe
from common.vendor_runtime import DriverBundle
from rokae.helios import joint_controller
from rokae.helios.inex_sdk_worker import serve
from rokae.helios.servo_eef import (
    CARTESIAN, ESTOP, JOINT, PLAN, SERVO_L_MODE, SYSTEM, HeadFeedback, HeliosServoEef,
    ServoSession, planner_snapshot, read_pose,
)


WIRE = SimpleNamespace(FMT_MOTION_REP="<IIIII", FMT_WP_LOAD_REP="<II", FMT_PART="<I",
                       FMT_HALT="<II", FMT_START_WP="<II", FMT_ROBOT_SET_MODE="<IIQ",
                       FMT_ROBOT_SET_MODE_REP="<IIi", PLAN_MODE_SERVO_L=5, PLAN_MODE_IDLE=0,
                       FMT_SERVO_CMD="<QIII4x6d6d7d7d3d", PLAN_SERVO_CMD_L=1)
POSE = (0.25, 0.2, 0.4, 0.0, 0.0, 0.6, 0.8)


def test_servol_wire_has_selected_arm_and_vendor_quaternion_order():
    client = Mock()
    client.connect.return_value = client.publish.return_value = 0
    client.call_rpc.return_value = (0, struct.pack(WIRE.FMT_ROBOT_SET_MODE_REP, 0, 0, 0))
    future = time.monotonic() + 2
    requests = [json.dumps(command) for command in (
        ("servo_l_target", (POSE, future)),
        ("servo_l_mode", ()),
        ("servo_l_target", (POSE, future)),
        ("servo_l_target", (POSE, time.monotonic() - 1)),
    )]
    replies = []
    serve(client, WIRE, "right", requests, replies.append)
    client.call_rpc.assert_called_once_with("robot/set_mode", struct.pack("<IIQ", 2, 5, 0), 1000)
    client.publish.assert_called_once()
    topic, data = client.publish.call_args.args
    values = struct.unpack(WIRE.FMT_SERVO_CMD, data)
    assert topic == "plan/servo_cmd"
    assert values[:4] == (1, 2, 1, 0)
    assert values[4:23] == (0.0,) * 19
    assert values[23:] == (*POSE[:3], 0.8, 0.0, 0.0, 0.6, 0.02, 0.0, 0.0)
    assert "unsupported" in replies[1]["error"]
    assert "expired" in replies[-1]["error"]


def test_worker_idle_mode_disarms_targets_for_the_selected_arm():
    client = Mock()
    client.connect.return_value = 0
    client.call_rpc.return_value = (0, struct.pack("<IIi", 0, 0, 0))
    requests = [json.dumps(command) for command in (
        ("servo_l_mode", ()),
        ("servo_l_idle", ()),
        ("servo_l_target", (POSE, time.monotonic() + 2)),
    )]
    replies = []
    serve(client, WIRE, "right", requests, replies.append)
    assert [call.args for call in client.call_rpc.call_args_list] == [
        ("robot/set_mode", struct.pack("<IIQ", 2, 5, 0), 1000),
        ("robot/set_mode", struct.pack("<IIQ", 2, 0, 0), 1000),
    ]
    assert "unsupported" in replies[-1]["error"]
    client.publish.assert_not_called()


@pytest.fixture
def headless_plan():
    plan = {key: {"planner_state": 0, "plan_mode": 0, "last_fault": 0}
            for key in ("body", "left_arm", "right_arm")}
    plan["global_active"] = 0
    now = time.monotonic()
    messages = {PLAN: (now, plan), ESTOP: (now, {"estop_active": 0}),
                SYSTEM: (now, {"state": 1, "powered_mask": 15, "cart_ref_frame_right": 0,
                               "robot_mode": 3, "profile": 1})}
    session = SimpleNamespace(messages=messages, part=2, side="right", group="right_arm",
                              head_feedback=HeadFeedback())
    for i in (2, 1, 0):
        messages[JOINT] = (now - i * 0.02, {"pos": {"head": [0.1, 0.0]}, "vel": {"head": [0, 0]}})
        session.head_feedback.observe(messages)
    return session


@pytest.mark.parametrize("profile,initial_mode,entry_calls", [
    (1, 0, [("profile", 3), ("servo_l_mode",)]),
    (3, 0, [("servo_l_mode",)]),
    (3, 5, [("servo_l_idle",), ("servo_l_mode",)]),
])
def test_position_profile_entry_clears_only_an_idle_servol_and_restores_profile(
    headless_plan, profile, initial_mode, entry_calls
):
    async def run():
        session = ServoSession("right")
        session.messages = headless_plan.messages
        session.head_feedback = headless_plan.head_feedback
        system = session.messages[SYSTEM][1]
        selected = session.messages[PLAN][1]["right_arm"]
        system.update(profile=profile, activity=0)
        selected.update(plan_mode=initial_mode, waypoint_total=0)
        session.owned = True
        session.lease_renewed_at = time.monotonic()
        calls = []
        pending_modes = []
        brake_speeds = []
        reply = None

        async def send_json(request):
            nonlocal reply
            params = request["params"]
            assert params["part"] == 2
            if request["method"] == "robot/set_motion_profile":
                calls.append(("profile", params["profile"]))
                system["profile"] = params["profile"]
                assert not brake_speeds
                # Simulate a controller that leaves this mode set after a profile request.
                result = {"status": 0}
            else:
                assert request["method"] == "robot/halt"
                assert params["brake_level"] == 0
                calls.append(("halt",))
                result = {"motion_mode": 0, "motion_active": 1}
                brake_speeds[:] = [0, 0.3, 0, 0, 0]
            reply = {"id": request["id"], "result": result}

        async def receive_json(timeout):
            return reply

        async def native(action, args):
            assert not pending_modes
            calls.append((action,))
            destination = {"servo_l_idle": 0, "servo_l_mode": 5}[action]
            # The first sample after each SDK acknowledgement still reports the old mode.
            pending_modes[:] = [selected["plan_mode"], destination, destination]

        async def sample(**kwargs):
            if pending_modes:
                selected["plan_mode"] = pending_modes.pop(0)
            speed = brake_speeds.pop(0) if brake_speeds else 0
            return SimpleNamespace(state="idle", velocities_deg_s=[speed] + [0] * 6)

        session.socket = SimpleNamespace(send_json=send_json, receive_json=receive_json)
        session.exchange_native = native
        session.ready_feedback = AsyncMock()
        session.renew_lease = AsyncMock()
        session.sample = sample

        await session.enter(threading.Event())
        assert calls == entry_calls
        assert session.restore_profile == profile
        await session.stop_stream("ws://localhost:8888/ws")
        assert session.halt_requested_at <= session.standstill_at <= time.monotonic()
        assert calls == entry_calls + [("halt",), ("profile", profile), ("servo_l_idle",)]
        assert system["profile"] == profile
        assert selected["plan_mode"] == 0

    asyncio.run(run())


@pytest.mark.parametrize("result,error,reason,expected_samples", [
    ({"motion_mode": 0, "motion_active": 0}, None, "standstill feedback missing", 1),
    ({"motion_mode": 0}, None, "did not acknowledge success", 0),
    ({"motion_mode": 0, "motion_active": True}, None, "did not acknowledge success", 0),
    ({"motion_mode": 0, "motion_active": 0, "reject_reason": 2}, None, "reject_reason=2", 0),
    (None, {"code": -32000, "message": "halt rejected"}, "halt rejected", 0),
])
def test_servo_halt_reply_alone_cannot_confirm_stop(result, error, reason, expected_samples):
    async def run():
        session = ServoSession("right")
        session.owned = True
        session.lease_renewed_at = time.monotonic()
        session.restore_profile = 3
        session.renew_lease = AsyncMock()
        session.socket = SimpleNamespace(send_json=AsyncMock(), receive_json=AsyncMock(
            return_value={"id": session.serial + 1, "result": result, "error": error},
        ))
        session.sample = AsyncMock(side_effect=TimeoutError("standstill feedback missing"))
        session.exchange_native = AsyncMock()
        exception = TimeoutError if expected_samples else RuntimeError
        with pytest.raises(exception, match=reason):
            await session.stop_stream("ws://localhost:8888/ws")
        session.socket.send_json.assert_awaited_once()
        assert session.sample.await_count == expected_samples
        session.exchange_native.assert_not_awaited()

    asyncio.run(run())


@pytest.mark.parametrize("after_reconnect", ["idle", "moving", "lease_lost"])
def test_servo_stop_replaces_worker_after_target_timeout(after_reconnect):
    async def run():
        session = ServoSession("right")
        session.owned = True
        session.lease_renewed_at = time.monotonic()
        session.restore_profile = 3
        plan = {"plan_mode": SERVO_L_MODE}
        session.messages = {PLAN: (0, {"right_arm": plan}), SYSTEM: (0, {"profile": 3})}
        session.rpc = AsyncMock()
        calls = []

        async def renew_lease():
            if "reconnect" in calls and after_reconnect == "lease_lost":
                session.owned = False
                raise RuntimeError("iNex control lease was lost")

        session.renew_lease = renew_lease

        async def stall():
            await asyncio.Future()

        old_worker = session.native = Mock(returncode=None, wait=AsyncMock())
        old_writer = session.native_writer = Mock(drain=AsyncMock())
        session.native_reader = SimpleNamespace(readline=stall)

        async def sample(**kwargs):
            moving = "reconnect" in calls and after_reconnect == "moving"
            return SimpleNamespace(state="running" if moving else "idle", velocities_deg_s=[0] * 7)

        async def read_idle_reply():
            plan["plan_mode"] = 0
            return b'{"result": {}}\n'

        async def reconnect(url, side):
            assert (url, side) == ("ws://localhost:8888/ws", "right")
            assert session.native is None
            old_worker.wait.assert_awaited_once()
            old_writer.close.assert_called_once()
            session.rpc.assert_any_await("robot/halt", {"part": 2, "brake_level": 0}, allow_halt_state=True)
            assert session.sample.await_count == 4
            calls.append("reconnect")
            session.native = Mock()
            session.native_writer = Mock(drain=AsyncMock())
            session.native_reader = SimpleNamespace(readline=read_idle_reply)

        session.sample = AsyncMock(side_effect=sample)
        session.open_native = reconnect
        with pytest.raises(asyncio.TimeoutError):
            await session.send(POSE, time.monotonic() + 1, threading.Event())
        old_worker.kill.assert_called_once()

        if after_reconnect != "idle":
            reason = "control lease was lost" if after_reconnect == "lease_lost" else "not at standstill"
            with pytest.raises(RuntimeError, match=reason):
                await session.stop_stream("ws://localhost:8888/ws")
            session.native_writer.write.assert_not_called()
            assert plan["plan_mode"] == SERVO_L_MODE
        else:
            await session.stop_stream("ws://localhost:8888/ws")
            assert plan["plan_mode"] == 0
            assert json.loads(session.native_writer.write.call_args.args[0]) == ["servo_l_idle", []]
        assert [json.loads(call.args[0])[0] for call in old_writer.write.call_args_list] == ["servo_l_target"]

    asyncio.run(run())


def test_mode_confirmation_timeout_reports_planner_without_rearming(monkeypatch, headless_plan):
    monkeypatch.setattr("rokae.helios.servo_eef.MODE_CONFIRM_TIMEOUT_S", 0.025)

    async def run():
        session = ServoSession("right")
        session.owned = True
        session.lease_renewed_at = time.monotonic()
        session.messages = headless_plan.messages
        session.head_feedback = headless_plan.head_feedback
        session.messages[SYSTEM][1].update(profile=3, activity=0)
        session.messages[PLAN][1]["right_arm"].update(plan_mode=5, waypoint_total=0)
        session.ready_feedback = AsyncMock()
        session.renew_lease = AsyncMock()
        session.exchange_native = AsyncMock()

        async def sample(**kwargs):
            await asyncio.sleep(0.005)

        session.sample = sample
        with pytest.raises(TimeoutError, match="last plan_mode=5, profile=3"):
            await session.enter(threading.Event())
        session.exchange_native.assert_awaited_once_with("servo_l_idle", ())
        assert session.restore_profile is None

    asyncio.run(run())


@pytest.mark.parametrize("location,field,value,reason", [
    (SYSTEM, "profile", 4, "select joint or Cartesian"),
    (SYSTEM, "activity", 1, "not confirmed idle"),
    (PLAN, "global_active", 1, "global_active=1"),
    ("right_arm", "planner_state", 3, "not confirmed idle"),
    ("right_arm", "last_fault", 2, "not confirmed idle"),
    ("right_arm", "waypoint_total", 1, "not confirmed idle"),
])
def test_existing_servol_must_have_no_activity_fault_or_queued_waypoints(
    headless_plan, location, field, value, reason
):
    async def run():
        session = ServoSession("right")
        session.messages = headless_plan.messages
        session.head_feedback = headless_plan.head_feedback
        session.messages[SYSTEM][1].update(profile=3, activity=0)
        selected = session.messages[PLAN][1]["right_arm"]
        selected.update(plan_mode=5, waypoint_total=0)
        data = selected if location == "right_arm" else session.messages[location][1]
        data[field] = value
        session.ready_feedback = AsyncMock()
        session.renew_lease = AsyncMock()
        session.rpc = AsyncMock()
        session.exchange_native = AsyncMock()
        with pytest.raises(RuntimeError, match=reason):
            await session.enter(threading.Event())
        session.rpc.assert_not_awaited()
        session.exchange_native.assert_not_awaited()
        assert session.restore_profile is None

    asyncio.run(run())


@pytest.mark.parametrize("side,part,mode,powered", [("left", 1, 0, 1), ("right", 2, 1, 2),
                                                     ("left", 1, 2, 3), ("right", 2, 2, 3),
                                                     ("left", 1, 3, 7), ("right", 2, 3, 7)])
def test_arm_partition_without_powered_head(headless_plan, side, part, mode, powered):
    session = headless_plan
    session.part, session.side, session.group = part, side, side + "_arm"
    system = session.messages[SYSTEM][1]
    system.update(robot_mode=mode, powered_mask=powered, cart_ref_frame_left=0)
    session.messages[JOINT][1]["vel"]["head"] = [1.0, 0.0]
    session.head_feedback = HeadFeedback()
    ServoSession.check(session, streaming=False)
    assert session.head_feedback.source == "head_unpowered"
    session.messages[PLAN][1][session.group]["plan_mode"] = SERVO_L_MODE
    ServoSession.check(session, streaming=True)
    system["powered_mask"] |= 8
    with pytest.raises(RuntimeError, match="head velocity"):
        ServoSession.check(session, streaming=True)


@pytest.mark.parametrize("fault", ["wrong_side", "mode_bool", "bad_mask", "busy_head", "lost_head",
                                   "other_arm", "body", "global", "unknown_group", "powered_head"])
def test_arm_partition_keeps_conflict_checks(headless_plan, fault):
    session = headless_plan
    system, plan = session.messages[SYSTEM][1], session.messages[PLAN][1]
    system.update(robot_mode=1, powered_mask=2)
    if fault == "wrong_side":
        system["robot_mode"] = 0
    elif fault == "mode_bool":
        system["robot_mode"] = True
    elif fault == "bad_mask":
        system["powered_mask"] = -1
    elif fault == "busy_head":
        plan["head"] = {"planner_state": 1}
    elif fault == "lost_head":
        plan["head"] = {"planner_state": 0}
        ServoSession.check(session, streaming=False)
        del plan["head"]
    elif fault == "other_arm":
        plan["left_arm"]["planner_state"] = 1
    elif fault == "body":
        plan["body"]["planner_state"] = 1
    elif fault == "global":
        plan["global_active"] = 1
    elif fault == "unknown_group":
        plan["neck"] = {"planner_state": 1}
    else:
        system["powered_mask"] |= 8
        session.messages[JOINT] = (time.monotonic(), {})
    with pytest.raises(RuntimeError):
        ServoSession.check(session, streaming=False)


def test_without_head_planner_requires_fresh_stationary_joints(headless_plan):
    session = headless_plan
    ServoSession.check(session, streaming=False)
    session.messages[PLAN][1]["right_arm"]["plan_mode"] = SERVO_L_MODE
    ServoSession.check(session, streaming=True)
    session.messages[JOINT] = (time.monotonic(), {"pos": {"head": [0.1, 0]}, "vel": {"head": [0, 1]}})
    with pytest.raises(RuntimeError, match="head velocity"):
        ServoSession.check(session, streaming=True)


@pytest.mark.parametrize("fault", ["global", "arm", "body", "missing", "nan", "replay", "lost", "busy",
                                   "stale", "drift", "alias"])
def test_no_implicit_idle_when_head_is_missing(headless_plan, fault):
    session = headless_plan
    plan = session.messages[PLAN][1]
    _, joints = session.messages[JOINT]
    if fault == "global":
        plan["global_active"] = 1
    elif fault == "arm":
        plan["left_arm"]["planner_state"] = 1
    elif fault == "body":
        del plan["body"]
    elif fault == "missing":
        del joints["vel"]
    elif fault == "nan":
        joints["vel"]["head"][1] = float("nan")
    elif fault == "drift":
        joints["pos"]["head"][1] = 0.5
    elif fault == "replay":
        session.head_feedback = HeadFeedback()
    elif fault == "lost":
        plan["head"] = {"planner_state": 0}
        ServoSession.check(session, streaming=False)
        del plan["head"]
    elif fault == "busy":
        plan["head"] = {"planner_state": 1}
    elif fault == "alias":
        plan["neck"] = {"planner_state": 1}
    session.messages[JOINT] = (time.monotonic() - (1 if fault == "stale" else 0), joints)
    for _ in range(3):
        with pytest.raises(RuntimeError):
            ServoSession.check(session, streaming=False)


def test_planner_diagnostics_distinguish_missing_from_busy():
    assert planner_snapshot({"head": {}, "left_arm": {"planner_state": 1},
                             "right_arm": {"planner_state": 0}}) == {
        "body": "missing group", "head": "missing planner_state", "left_arm": 1, "right_arm": 0}


def test_hmi_tcp_is_converted_from_millimetres_to_motus_pose():
    assert read_pose({"left_arm": dict(x=250, y=200, z=400, qw=0.8, qx=0, qy=0, qz=0.6)},
                     "left_arm") == pytest.approx(POSE)
    with pytest.raises(RuntimeError, match="missing"):
        read_pose({}, "right_arm")


@pytest.mark.parametrize("side", ["left", "right"])
def test_published_feedback_matches_advertised_fields(monkeypatch, side):
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    card.dispatch("config", {"side": side})
    card.publisher = Mock()
    info = card.dispatch("info", {})
    control, state = info["control_interface"], info["state_interface"]
    group = f"{side}_arm"
    angles = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
    now = time.monotonic()
    session = SimpleNamespace(group=group, head_feedback=HeadFeedback(), messages={
        JOINT: (now, {"pos": {group: angles}}), CARTESIAN: (now, {})})
    session.messages[PLAN] = (now, {group: {"planner_state": 3}})
    stamp = card._publish(session, POSE)
    assert card.info()["planner_states"][group] == 3
    assert card.info()["planner_stamp_ms"] > 0
    sample = json.loads(card.publisher.publish.call_args.args[0].data)
    assert state["topic"] == info["topic_out"][0]["topic"]
    assert state["format"] == info["topic_out"][0]["format"] == "state/joint"
    assert state["stamp_source"] == "driver_receive"
    assert sample["stamp_ms"] == stamp
    assert sample["schema"] == state["schema"] == control["control_interface"]
    assert sample["kind"] == state["kind"] == "joint_state"
    joints, tcp = state["fields"]["values"], state["fields"]["eef"]
    assert sample["values"] == angles
    assert sample["mode"] == joints["mode"] == "joint_position"
    assert sample["units"] == joints["units"] == {"angle": "rad"}
    assert len(angles) == joints["dof"] == sample["dof"]
    assert sample["joint_names"] == joints["joint_names"] == [f"{side}_joint_{i}" for i in range(1, 8)]
    assert sample["eef"] == list(POSE)
    assert len(sample["eef"]) == tcp["dof"] == control["dof"]
    assert sample["frame"] == tcp["frame"] == control["frame"] == "world"
    assert tcp["mode"] == control["mode"] == "eef_pose"
    assert tcp["units"] == control["units"]
    assert tcp["joint_names"] == control["joint_names"]
    with pytest.raises(RuntimeError, match="TCP feedback"):
        card._publish(session, angles)
    card.publisher.publish.assert_called_once()


def test_canvas_timing_survives_empty_session_without_starting_motion():
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    card._run = AsyncMock(return_value="paused")
    card._receive(SimpleNamespace(data=json.dumps(_command(1))))
    card._report(stop_confirmed=True)
    card._work()
    card._launch()
    card.thread.join(timeout=1)
    assert not card.thread.is_alive()
    result = card.dispatch("read_timing", {})
    assert result["timing"] == {} and result["stop_confirmed"] is None
    assert result["last_session"]["timing"]["received"] == 1
    assert result["last_session"]["stop_confirmed"] is True
    result["last_session"]["timing"].clear()
    assert card.dispatch("read_timing", {})["last_session"]["timing"]["received"] == 1
    assert card._run.await_count == 2


def test_canvas_actions_include_read_only_timing():
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    schema = card.get_tool()["inputSchema"]
    assert set(schema["x-action-params"]) == {"pause", "resume", "read_timing"}
    assert {hook["action"] for hook in schema["x-hooks"].values()} == {"pause"}


@pytest.mark.parametrize("action,final_state", [("pause", "paused"), ("stop", "idle")])
def test_canvas_stop_finishes_in_the_worker_without_blocking_hook(action, final_state):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    node = card.node = Mock()
    card.input_topic = "/policy/eef"
    completed = threading.Event()

    async def run():
        assert await asyncio.to_thread(completed.wait, 2)
        card._report(stop_confirmed=True)
        return "paused"

    card._run = run
    card._launch()
    worker = card.thread
    try:
        assert card.dispatch(action, {}) == {"state": "stopping", "stop_confirmed": None}
        assert card.cancelled.is_set()
        card._report(state="running")
        assert card.dispatch("resume", {})["state"] == "stopping"
        node.destroy_node.assert_not_called()
    finally:
        completed.set()
        worker.join(timeout=2)
    assert not worker.is_alive()
    assert card.info()["state"] == final_state
    assert card.info()["stop_confirmed"] is True
    if action == "stop":
        assert card.info()["input_topic"] is None
        node.destroy_node.assert_called_once()
    else:
        assert card.info()["input_topic"] == "/policy/eef"
        node.destroy_node.assert_not_called()


def test_canvas_disconnect_preserves_failed_stop():
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    node = card.node = Mock()
    card.input_topic = "/policy/eef"
    card._report(state="error", stop_confirmed=False, reason="halt failed")
    result = card.dispatch("stop", {})
    assert result["state"] == "error"
    assert result["stop_confirmed"] is False and result["reason"] == "halt failed"
    assert card.info()["input_topic"] is None and card.cancelled.is_set()
    assert card.dispatch("stop", {})["state"] == "error"
    card.ros2.executor_core.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()


@pytest.mark.parametrize("completes", [True, False])
def test_driver_shutdown_waits_for_servo_cleanup_and_reports_timeout(capsys, completes):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    node = card.node = Mock()
    thread = card.thread = Mock()
    thread.is_alive.return_value = True
    card._report(state="running")

    def join(*, timeout):
        assert card.cancelled.is_set()
        assert timeout > 13.28
        node.destroy_node.assert_not_called()
        if completes:
            card._report(state="paused", stop_confirmed=True)
            thread.is_alive.return_value = False

    thread.join.side_effect = join
    DriverBundle([card]).stop_all()
    assert card.dispatch("resume", {})["state"] == "unavailable"
    if not completes:
        assert "ServoL stop is still unconfirmed" in capsys.readouterr().out
        assert card.info()["stop_confirmed"] is False
        node.destroy_node.assert_not_called()
    else:
        assert card.info()["stop_confirmed"] is True
        node.destroy_node.assert_called_once()


def test_shutdown_reuses_original_deadline(monkeypatch):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    monkeypatch.setattr(time, "monotonic", lambda: 100.0)
    deadline = card.begin_shutdown()
    assert 100 < deadline < 130
    monkeypatch.setattr(time, "monotonic", lambda: deadline - 2)
    card.thread = Mock()
    card.thread.is_alive.return_value = False
    card.stop()
    card.thread.join.assert_called_once_with(timeout=2)


def test_shutdown_interrupts_an_already_pending_cleanup_wait():
    async def run():
        card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
        started = asyncio.Event()
        cancelled = asyncio.Event()

        async def stalled():
            started.set()
            try:
                await asyncio.Event().wait()
            finally:
                cancelled.set()

        task = asyncio.create_task(card._cleanup_step(stalled(), time.monotonic() + 40))
        await started.wait()
        card.shutdown_deadline = time.monotonic()
        done, _ = await asyncio.wait({task}, timeout=1)
        assert task in done and cancelled.is_set()
        with pytest.raises(asyncio.TimeoutError):
            task.result()

    asyncio.run(run())


def test_stream_intervals_exclude_preparation_and_first_packet_wait(monkeypatch):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    packet = SimpleNamespace(data=json.dumps(_command(1)))
    now = 10.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    card._receive(packet)
    card._report(state="preparing")
    now = 12.0
    card._stream_ready(10.0, POSE, 123)
    now = 12.1
    card._receive(packet)
    assert "max_stream_interval_ms" not in card.info()["timing"]
    for now in (12.15, 12.23, 12.28):
        card._receive(packet)
    timing = card.dispatch("read_timing", {})["timing"]
    assert timing["received"] == 5 and timing["stream_received"] == 4
    assert timing["prepare_duration_ms"] == 2000
    assert timing["first_stream_wait_ms"] == pytest.approx(100)
    assert timing["max_interval_ms"] == pytest.approx(2100)
    assert timing["max_stream_interval_ms"] == pytest.approx(80)


def test_receive_records_intervals_and_packet_ages(monkeypatch):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    packet = SimpleNamespace(data=json.dumps({"stamp_ms": 9900, "obs_stamp_ms": 9800}))
    monkeypatch.setattr(time, "time", lambda: 10.0)
    for now in (1.0, 1.125):
        monkeypatch.setattr(time, "monotonic", lambda: now)
        card._receive(packet)
    timing = card.info()["timing"]
    assert timing["received"] == 2 and timing["max_interval_ms"] == 125
    assert timing["max_command_age_ms"] == 100 and timing["max_observation_age_ms"] == 200


def test_standard_registry_excludes_unvalidated_servo(monkeypatch):
    monkeypatch.setenv("HELIOS_SERVO_EEF_ENABLED", "1")
    monkeypatch.setenv("HELIOS_JOINT_MOVE_ENABLED", "0")
    monkeypatch.setitem(sys.modules, "rokae.helios.depth", SimpleNamespace(create_depth_card=Mock()))
    monkeypatch.setattr(logsafe, "install", Mock())
    path = Path(__file__).resolve().parents[1] / "rokae/helios/main.py"
    spec = spec_from_file_location("rokae.helios._shutdown_test", path)
    entrypoint = module_from_spec(spec)
    spec.loader.exec_module(entrypoint)
    for module in ("rclpy", "rclpy.context", "rclpy.executors"):
        monkeypatch.setitem(sys.modules, module, Mock())
    monkeypatch.setattr(entrypoint, "chassis_feedback", lambda _: {"batteries": None, "speed_feedback": None})
    for name in ("HeliosJoints", "HeliosBattery", "HeliosCamera", "create_depth_card", "HeliosImu",
                 "HeliosOdometry", "HeliosRelativeMove", "HeliosJointMove", "ArmTeach", "TrajectoryTeach",
                 "HeliosMic", "HeliosSpeaker"):
        plugin = SimpleNamespace(get_tool=lambda name=name: {"name": name})
        monkeypatch.setattr(entrypoint, name, Mock(return_value=plugin))

    class RegistryCaptured(Exception):
        pass

    def capture(plugins):
        names = {item["name"] for item in DriverBundle(plugins).get_all_tools()}
        assert "HeliosJointMove" in names
        assert names.isdisjoint({"servo_eef", "eef_test_source"})
        raise RegistryCaptured

    monkeypatch.setattr(entrypoint, "DriverBundle", capture)
    with pytest.raises(RegistryCaptured):
        entrypoint.main()


def test_canvas_can_replay_arm_config_without_reconnecting():
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", Mock(), threading.Lock())
    card.dispatch("config", {"side": "right"})
    node = card.node = Mock()
    card.input_topic = "/policy/eef"
    card._report(state="waiting")
    for args in ({"side": "right"}, {}):
        assert card.dispatch("config", args) == {"state": "configured", "side": "right"}
    assert card.node is node and card.input_topic == "/policy/eef"
    assert card.info()["state"] == "waiting"
    with pytest.raises(ValueError, match="stop servo_eef before switching from right to left"):
        card.dispatch("config", {"side": "left"})
    assert card.side == "right"
    card.dispatch("stop", {})
    node.destroy_node.assert_called_once()
    assert card.dispatch("config", {"side": "left"})["side"] == "left"


@pytest.mark.parametrize("side", [None, "", "both", ["left"]])
def test_invalid_arm_is_rejected_even_when_disconnected(side):
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    with pytest.raises(ValueError, match="invalid servo_eef side"):
        card.dispatch("config", {"side": side})
    assert card.side == "left" and card.node is None


def _command(seq):
    now_ms = int(time.time() * 1000)
    return {"schema": "motus.control/1", "mode": "eef_pose", "dof": 7,
            "source": "policy", "seq": seq, "stamp_ms": now_ms, "obs_stamp_ms": now_ms - 10,
            "ttl_ms": 100, "values": [POSE[0] + 0.001, *POSE[1:]]}


@pytest.mark.parametrize("observation,reason", [("missing", "obs_stamp_ms"), ("stale", "limit 500 ms")])
def test_invalid_observation_rejected_before_acquiring_control(monkeypatch, observation, reason):
    class Session:
        async def connect_feedback(self, url):
            pass

        async def read(self):
            return POSE

        async def close(self):
            pass

    session = Session()
    session.restore_profile = None
    session.acquire_lease = Mock()
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock(),
                          session_factory=lambda side: session)
    card.side = "right"
    monkeypatch.setattr(card, "_publish", Mock())

    def take():
        card.cancelled.set()  # Finish the loop after processing this packet.
        packet = _command(1)
        if observation == "missing":
            del packet["obs_stamp_ms"]
        else:
            packet["obs_stamp_ms"] = packet["stamp_ms"] - 501
        return packet

    monkeypatch.setattr(card, "_take", take)
    asyncio.run(card._run())
    assert reason in card.info()["command_rejection"]
    session.acquire_lease.assert_not_called()


@pytest.mark.parametrize("target", [
    (POSE[0] + 0.051, *POSE[1:]),
    (*POSE[:3], 0, 0, 0, 1),
])
def test_servo_rejects_out_of_envelope_targets_before_acquiring_control(monkeypatch, target):
    session = SimpleNamespace(restore_profile=None, connect_feedback=AsyncMock(),
                              read=AsyncMock(return_value=POSE), acquire_lease=AsyncMock(),
                              close=AsyncMock())
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock(),
                          session_factory=lambda side: session)
    monkeypatch.setattr(card, "_publish", Mock())

    def take():
        return dict(_command(1), values=target)

    monkeypatch.setattr(card, "_take", take)
    with pytest.raises(RuntimeError, match="requested TCP exceeds the ServoL session envelope"):
        asyncio.run(card._run())
    session.acquire_lease.assert_not_awaited()
    session.close.assert_awaited_once()


@pytest.mark.parametrize("finish", ["watchdog", "no_first_target", "pause", "feedback_lost",
                                    "actual_outside_envelope", "halt_failed", "preflight_failed", "mode_ack_lost"])
def test_servo_flow_stops_before_releasing_control(monkeypatch, finish):
    events = []
    lock = threading.Lock()
    sent = False
    seq = 0

    class Session:
        def __init__(self, side):
            assert side == "right"
            self.restore_profile = None

        async def connect_feedback(self, url):
            events.append("connect")

        async def read(self):
            nonlocal seq
            await asyncio.sleep(0.002)
            if finish == "no_first_target" and "enter" in events:
                return POSE
            if sent:
                if finish == "feedback_lost":
                    raise RuntimeError("feedback lost")
                if finish == "actual_outside_envelope":
                    return (POSE[0] + 0.051, *POSE[1:])
                return POSE
            seq += 1
            with card.lock:
                card.pending = _command(seq)
            return POSE

        def check(self, *, streaming):
            pass

        async def acquire_lease(self):
            assert lock.locked()
            events.append("acquire")

        async def open_native(self, url, side):
            events.append("native")

        async def enter(self, cancelled):
            events.append("enter")
            if finish == "preflight_failed":
                raise RuntimeError("preflight failed before mode change")
            self.restore_profile = 1
            if finish == "mode_ack_lost":
                raise RuntimeError("mode acknowledgement lost")

        async def send(self, pose, deadline, cancellation):
            nonlocal sent
            assert deadline > time.monotonic()
            assert pose[0] - POSE[0] <= 0.02 * 0.02 / math.sqrt(3) + 1e-12
            sent = True
            events.append("send")
            if finish == "pause":
                card.cancelled.set()
            return True

        async def stop_stream(self, url):
            assert lock.locked()
            events.append("halt")
            if finish == "halt_failed":
                raise RuntimeError("halt failed")

        async def close(self):
            events.append("close")

    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, lock,
                          session_factory=Session)
    card.side = "right"
    monkeypatch.setattr(card, "_publish", Mock())
    asyncio.run(asyncio.wait_for(asyncio.to_thread(card._work), 2))
    expected = ["connect", "acquire", "native", "enter"]
    if finish not in ("no_first_target", "preflight_failed", "mode_ack_lost"):
        expected.append("send")
    if finish != "preflight_failed":
        expected.append("halt")
    assert events == expected + ["close"]
    if finish == "no_first_target":
        assert card.info()["watchdog_reason"] == "TCP command deadline reached"
    elif finish in ("watchdog", "halt_failed"):
        assert "command or observation expired" in card.info()["watchdog_reason"]
    else:
        assert card.info()["watchdog_reason"] is None
    assert not lock.locked()
    expected_stop = None if finish == "preflight_failed" else finish != "halt_failed"
    assert card.info().get("stop_confirmed") is expected_stop
    timing = card.info()["timing"]
    assert timing.get("sdk_sent", 0) == events.count("send")
    assert ("prepare_duration_ms" in timing) == (finish not in ("mode_ack_lost", "preflight_failed"))
    errors = ("feedback_lost", "actual_outside_envelope", "halt_failed", "preflight_failed", "mode_ack_lost")
    assert card.info()["state"] == ("error" if finish in errors else "paused")


@pytest.mark.parametrize("enabled,reason", [
    (None, "HELIOS_SERVO_EEF_ENABLED is off"),
    ("0", "HELIOS_SERVO_EEF_ENABLED is off"),
    ("1", "iNex SDK is missing"),
])
def test_start_requires_explicit_opt_in_before_artifact_checks(monkeypatch, enabled, reason):
    if enabled is None:
        monkeypatch.delenv("HELIOS_SERVO_EEF_ENABLED", raising=False)
    else:
        monkeypatch.setenv("HELIOS_SERVO_EEF_ENABLED", enabled)
    monkeypatch.setattr("rokae.helios.servo_eef.missing_native_artifacts", lambda: ["iNex SDK is missing"])
    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    assert card.dispatch("start", {"input_topic": "/policy/eef"}) == {"state": "unavailable", "reason": reason}
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.get_tool()["topic_in"][0]["format"] == "control/eef"
    info = card.dispatch("info", {})
    interface = info["control_interface"]
    assert (interface["mode"], interface["dof"], interface["frame"]) == ("eef_pose", 7, "world")
    assert info["safety_envelope"] == {
        "relative_to_session_start": {"max_translation_m": 0.05, "max_rotation_rad": math.radians(15)},
        "tracking_error_relative_to_latest_target": {
            "max_translation_m": 0.02, "max_rotation_rad": math.radians(10),
        },
    }


def test_servo_start_requires_sdk_files_without_callback_certificate(monkeypatch, tmp_path):
    monkeypatch.setenv("HELIOS_SERVO_EEF_ENABLED", "1")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    (tmp_path / "env.sh").touch()
    machine_id = tmp_path / "machine_id"
    machine_id.write_text("test-machine")
    monkeypatch.setattr(joint_controller, "INEX_SDK_DIR", tmp_path)
    monkeypatch.setattr(joint_controller, "INEX_MACHINE_ID_FILE", machine_id)

    card = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    card._connect = Mock()
    card._launch = Mock()
    assert card.dispatch("start", {"input_topic": "/policy/eef"})["state"] == "ready"
    card._launch.assert_called_once()
    assert joint_controller.missing_motion_artifacts() == ["Agent Core certificate (AGENT_CORE_CA_CERT unset)"]
