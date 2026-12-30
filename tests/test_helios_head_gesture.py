import asyncio
import ctypes
import io
import json
import math
import os
from pathlib import Path
import socket
import ssl
import struct
import subprocess
import sys
import threading
import time
from unittest.mock import AsyncMock, MagicMock, Mock

import pytest
import yaml

from common.vendor_runtime import DriverBundle, load_config, make_handler
from rokae.helios import head, inex_session
from rokae.helios.arm_teach import AcceptedTeachAction
from rokae.helios.head import HeliosHead, InexHeadSession
from rokae.helios.joint_move import ActionId


TEST_CONFIG = {"state_url": "ws://inex.test:8888/ws"}


def make_cert(root):
    cert = root / "core.pem"
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                    "-subj", "/CN=phanthy-motus", "-keyout", str(root / "core.key"), "-out", str(cert)],
                   check=True, capture_output=True)
    return cert


@pytest.fixture(scope="module")
def core_cert(tmp_path_factory):
    return make_cert(tmp_path_factory.mktemp("head-core"))


@pytest.fixture
def configured_core(monkeypatch, core_cert):
    monkeypatch.setenv("AGENT_CORE_URL", "https://127.0.0.1:15678")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(core_cert))


def enabled_driver(**kwargs):
    driver = HeliosHead(TEST_CONFIG, **kwargs)
    assert driver.dispatch("config", {"head_control": "enabled"})["motion_enabled"]
    return driver


def test_head_tool_lookup_without_action_is_read_only(monkeypatch):
    driver = enabled_driver()
    bundle = DriverBundle([driver])
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)
    for args in ({}, {"action": driver.PREFIX}, {"confirm_motion": True}):
        assert bundle.dispatch(driver.PREFIX, args) == driver.get_tool()
    assert bundle.dispatch(driver.PREFIX, {"action": "info"}) == {
        "state": "ready", "motion_enabled": True, "completion_failed": False,
    }
    assert "error" in bundle.dispatch(driver.PREFIX, {"action": "unknown"})
    worker.assert_not_called()


def test_head_worker_start_failure_closes_admission(monkeypatch, configured_core):
    gate = threading.Lock()
    driver = enabled_driver(motion_gate=gate)
    worker = Mock()
    worker.return_value.start.side_effect = RuntimeError("cannot start thread")
    monkeypatch.setattr(head.threading, "Thread", worker)
    assert "error" in driver.dispatch("reset", {"confirm_motion": True})
    driver.response_sent(ActionId(worker.call_args.kwargs["args"][0]))
    assert driver.active_id is None and driver.worker is None
    assert not driver._response_sent.is_set()
    assert not gate.locked()
    assert driver.dispatch("info", {})["state"] == "ready"


@pytest.mark.parametrize(
    ("action", "waypoints"),
    [
        ("nod", [((0, 12), 0), ((0, 0), 0)] * 2),
        ("shake", [((-25, 0), 0), ((25, 0), 0)] * 2 + [((0, 0), 0)]),
        ("scan", [((25, 0), 1.0), ((0, 0), 0), ((-25, 0), 1.0), ((0, 0), 0)] * 2),
        ("reset", [((0, 0), 0)]),
    ],
)
def test_head_gesture_defaults(monkeypatch, configured_core, action, waypoints):
    driver = enabled_driver()
    execute = AsyncMock()
    monkeypatch.setattr(driver, "execute", execute)
    complete = capture_completion(monkeypatch)
    bundle = DriverBundle([driver])

    result = bundle.dispatch("head_gesture", {"action": action, "confirm_motion": True})

    assert result["state"] == "running"
    assert result["speed_deg_s"] == 25
    bundle.action_response_sent(result["action_id"])
    action_id, status, receipt = complete()
    assert (action_id, status) == (result["action_id"], "completed")
    assert receipt["targets_deg"] == [pose for pose, _ in waypoints]
    assert receipt["speed_deg_s"] == 25
    execute.assert_awaited_once()
    assert execute.await_args.args[:2] == (waypoints, 25)


@pytest.fixture
def native_head(monkeypatch, tmp_path):
    (tmp_path / "env.sh").touch()
    monkeypatch.setattr(head, "INEX_SDK_DIR", tmp_path)
    monkeypatch.setattr(head, "INEX_MACHINE_ID_FILE", tmp_path / "machine_id")
    head.INEX_MACHINE_ID_FILE.write_text("test-peer")
    proc = Mock(returncode=0, wait=AsyncMock(return_value=0))
    proc.stdout.readline = AsyncMock(side_effect=[b"ready\n", b"cleared\n"])
    proc.stdin.drain = AsyncMock()
    monkeypatch.setattr(asyncio, "create_subprocess_exec", AsyncMock(return_value=proc))
    return proc


@pytest.fixture
def mock_head_socket(monkeypatch, native_head):
    client = MagicMock()
    client.__aenter__.return_value = client
    socket = MagicMock(send_json=AsyncMock())
    client.ws_connect = AsyncMock(return_value=socket)
    monkeypatch.setattr(head.aiohttp, "ClientSession", lambda: client)


@pytest.fixture
def timed_session(monkeypatch, mock_head_socket):
    session = Mock(spec=InexHeadSession)
    session.fresh.return_value = True
    session.check.return_value = False
    session.start_angles_deg.return_value = [0, 0]
    session.head_angles_deg.return_value = [0, 0]
    session.head_limits.return_value = head.HEAD_MODEL_LIMITS_DEG
    monkeypatch.setattr(head, "InexHeadSession", lambda *args: session)
    return session


@pytest.mark.parametrize("action, args, expected_seconds", [
    ("nod", {}, 4 * (0.9 + 0.45 + 0.45 + 2 + 0.9)),
    ("scan", {}, 8 * 3.70 + (25 + 7 * 25.5) / 25 + 4 * 1.9),
    ("shake", {"cycles": 5}, 4.70 + 9 * (2.70 + 1.5 * 50.5 / 25) + 4.72),
])
def test_preflight_reserves_travel_dwell_and_one_inflight_renewal(monkeypatch, timed_session, action, args, expected_seconds):
    driver = enabled_driver()
    waypoints = driver.build_waypoints(action, head._motion_values(action, args))
    clock = Mock()
    clock.monotonic.return_value = 100
    monkeypatch.setattr(head, "time", clock)
    wait_for = AsyncMock(wraps=asyncio.wait_for)
    monkeypatch.setattr(head.asyncio, "wait_for", wait_for)

    asyncio.run(driver.execute(waypoints, 25, threading.Event()))

    # Exclude ws_connect. Every remaining timeout belongs to a move or dwell.
    limits = [call.args[1] for call in wait_for.await_args_list[1:]]
    assert len(limits) == len(waypoints) + sum(bool(hold) for _, hold in waypoints)
    assert sum(limits) == pytest.approx(expected_seconds)
    deadline = timed_session.ensure_head_power.await_args.args[0]
    # The frozen clock leaves enough surplus for every renewal tail.
    reserved = sum(limits) - (len(waypoints) - 1) * 0.9
    assert deadline + reserved == pytest.approx(100 + head.MAX_SEQUENCE_SECONDS)
    assert timed_session.move.await_count == len(waypoints)


def test_slow_renewal_never_spends_next_move_or_cleanup_time(monkeypatch, timed_session):
    clock = Mock()
    clock.monotonic.return_value = 0
    monkeypatch.setattr(head, "time", clock)
    limits = []

    async def use_remaining_power_time(deadline):
        clock.monotonic.return_value = deadline - 0.1

    async def use_whole_window(coro, timeout):
        if timed_session.ensure_head_power.await_count:
            limits.append(timeout)
            clock.monotonic.return_value += timeout
        return await coro

    timed_session.ensure_head_power.side_effect = use_remaining_power_time
    monkeypatch.setattr(head.asyncio, "wait_for", use_whole_window)
    asyncio.run(enabled_driver().execute([((25, 0), 0), ((0, 0), 0)], 25, threading.Event()))
    assert limits == pytest.approx([4.70, 3.82 + 0.1])
    assert clock.monotonic() == pytest.approx(head.MAX_SEQUENCE_SECONDS)


def test_scan_will_not_start_a_dwell_that_spends_the_return_budget(monkeypatch, timed_session):
    clock = Mock()
    clock.monotonic.return_value = 0
    monkeypatch.setattr(head, "time", clock)

    async def late_move(*_):
        # Two seconds remain, enough to hold but not to return to center.
        clock.monotonic.return_value = head.MAX_SEQUENCE_SECONDS - 2

    timed_session.move.side_effect = late_move
    with pytest.raises(TimeoutError, match="观察停留超时"):
        asyncio.run(enabled_driver().execute([((25, 0), 1), ((0, 0), 0)], 25, threading.Event()))
    timed_session.dwell.assert_not_awaited()
    timed_session.move.assert_awaited_once()
    timed_session.close.assert_awaited_once()


@pytest.mark.parametrize("action, args", [
    ("shake", {"cycles": 5, "shake_amplitude": 45}),
    ("scan", {"cycles": 3, "scan_hold": 3}),
    ("nod", {"cycles": 1, "speed": 0.7}),
])
def test_over_budget_gestures_never_power_or_move(timed_session, action, args):
    driver = enabled_driver()
    values = head._motion_values(action, args)
    waypoints = driver.build_waypoints(action, values)
    with pytest.raises(ValueError, match="预计动作时间过长"):
        asyncio.run(driver.execute(waypoints, values["speed"], threading.Event()))
    timed_session.ensure_head_power.assert_not_awaited()
    timed_session.move.assert_not_awaited()
    timed_session.close.assert_awaited_once()


def test_no_motion_and_late_power_do_not_start_a_waypoint(monkeypatch, timed_session):
    driver = enabled_driver()
    asyncio.run(driver.execute([((0, 0), 0)], 25, threading.Event()))
    timed_session.ensure_head_power.assert_not_awaited()
    clock = Mock()
    clock.monotonic.return_value = 0
    monkeypatch.setattr(head, "time", clock)

    async def late_power(deadline):
        clock.monotonic.return_value = deadline + 0.01

    timed_session.ensure_head_power.side_effect = late_power
    with pytest.raises(ValueError, match="上电后剩余时间不足"):
        asyncio.run(driver.execute([((25, 0), 0)], 25, threading.Event()))
    timed_session.move.assert_not_awaited()


def test_waypoint_timeout_prevents_later_motion_and_runs_cleanup(monkeypatch, timed_session):
    driver = enabled_driver()
    monkeypatch.setattr(head, "RENEWAL_TIMEOUT_S", 0)
    monkeypatch.setattr(head, "_move_timeout", lambda *args: 0.01)
    cancelled = threading.Event()

    async def stalled(*args):
        try:
            await asyncio.Future()
        finally:
            cancelled.set()

    timed_session.move.side_effect = stalled
    with pytest.raises(TimeoutError, match="头部动作超时") as error:
        asyncio.run(driver.execute([((25, 0), 0), ((0, 0), 0)], 25, threading.Event()))
    assert "实测 [0, 0]°" in str(error.value)
    assert cancelled.is_set()
    timed_session.move.assert_awaited_once()
    timed_session.close.assert_awaited_once()


@pytest.mark.parametrize("case", ["missing", "malformed", "overflow"])
def test_waypoint_timeout_survives_unreadable_feedback(timed_session, case):
    session = InexHeadSession(Mock(), threading.Event())
    if case != "missing":
        frame = feedback()[head.JOINT]
        frame["pos"]["head"][0] = None if case == "malformed" else 10**400
        session.state[head.JOINT] = (time.monotonic(), frame)
    timed_session.head_angles_deg.side_effect = session.head_angles_deg
    timed_session.move.side_effect = TimeoutError("start reply timeout")

    with pytest.raises(TimeoutError, match="头部动作超时（时限") as error:
        asyncio.run(enabled_driver().execute([((25, 0), 0), ((0, 0), 0)], 25, threading.Event()))
    assert "目标 (25, 0)°，实测 未知" in str(error.value)
    assert "start reply timeout" in str(error.value)
    timed_session.move.assert_awaited_once()
    timed_session.close.assert_awaited_once()


@pytest.mark.parametrize("case", ["staggered", "cached", "timeout", "cancel"])
def test_initial_feedback_must_be_fresh_together(monkeypatch, mock_head_socket, case):
    clock = Mock()
    clock.monotonic.return_value = 10.0
    monkeypatch.setattr(head, "time", clock)
    cancelled = threading.Event()
    session = InexHeadSession(None, cancelled)
    session.acquire_control = AsyncMock()
    session.head_limits = AsyncMock(return_value=head.HEAD_MODEL_LIMITS_DEG)
    session.ensure_head_power = AsyncMock()
    session.move = AsyncMock()
    session.close = AsyncMock()
    monkeypatch.setattr(head, "InexHeadSession", lambda *_: session)

    readings = feedback()
    if case == "cached":
        session.state = {topic: (9.9, data) for topic, data in readings.items()}

    async def receive(remaining):
        now = clock.monotonic()
        assert remaining == pytest.approx(12.0 - now)
        if now == 10.0:
            # The joint frame arrives first, then ages out before the last topic.
            session.state[head.JOINT] = (10.1, readings[head.JOINT])
            clock.monotonic.return_value = 10.1
        elif now == 10.1:
            for topic in head.TOPICS:
                if topic != head.JOINT:
                    session.state[topic] = (11.2, readings[topic])
            clock.monotonic.return_value = 11.2
            if case == "cancel":
                cancelled.set()
        elif case == "timeout":
            clock.monotonic.return_value = 12.0
        else:
            session.state[head.JOINT] = (11.3, readings[head.JOINT])
            clock.monotonic.return_value = 11.3

    session.receive = AsyncMock(side_effect=receive)
    run = enabled_driver().execute([((0, 10), 0)], 25, cancelled)
    if case in ("timeout", "cancel"):
        with pytest.raises(TimeoutError if case == "timeout" else head.HeadMotionCancelled):
            asyncio.run(run)
        session.head_limits.assert_not_awaited()
        session.ensure_head_power.assert_not_awaited()
        session.move.assert_not_awaited()
    else:
        asyncio.run(run)
        assert session.receive.await_count == 3
        session.move.assert_awaited_once()
    session.close.assert_awaited_once()


def test_head_gesture_schema_requires_confirmation_only_for_motion():
    schema = HeliosHead(TEST_CONFIG).get_tool()["inputSchema"]
    motion_actions = ["nod", "shake", "scan", "reset"]
    assert schema["x-is-dangerous"] is True
    assert schema["x-resource"] == ["head", "arm", "waist", "leg"]
    confirmation = schema["properties"]["confirm_motion"]
    assert confirmation["type"] == "boolean" and confirmation["const"] is True
    assert schema["required"] == ["action"]
    assert "allOf" not in schema
    for action in motion_actions:
        action_schema = schema["x-action-params"][action]
        assert "confirm_motion" in action_schema["params"]
        assert action_schema["required"] == ["confirm_motion"]
    assert schema["x-action-params"]["cancel"]["params"] == []
    assert not schema["x-action-params"]["cancel"].get("required")
    assert enabled_driver().dispatch("cancel", {}) == {"state": "idle", "reason": "no_active_motion"}


def test_head_gesture_displays_parameter_ranges_and_defaults():
    fields = HeliosHead(TEST_CONFIG).get_tool()["inputSchema"]["properties"]
    expected = {
        "cycles": "1–5",
        "speed": "0.25–25",
        "scan_hold": "0.2–3",
        "nod_amplitude": ">0.5, ≤40",
        "shake_amplitude": ">0.5, ≤90",
        "scan_amplitude": ">0.5, ≤90",
    }
    for name, bounds in expected.items():
        field = fields[name]
        assert field["description"].startswith(f"Range {bounds}. Default {field['default']:g}. ")


@pytest.mark.parametrize(("action", "parameter", "value", "accepted"), [
    ("nod", "nod_amplitude", 40, True),
    ("nod", "nod_amplitude", 40.01, False),
    ("nod", "nod_amplitude", 0.5, False),
    ("shake", "shake_amplitude", 90, True),
    ("shake", "shake_amplitude", 90.01, False),
    ("scan", "scan_amplitude", 90, True),
    ("scan", "scan_amplitude", 90.01, False),
    ("reset", "speed", 0.25, True),
    ("reset", "speed", 0.24, False),
    ("reset", "speed", 25, True),
    ("reset", "speed", 30, False),
    ("reset", "speed", None, False),
])
def test_head_gesture_parameter_ranges(monkeypatch, configured_core, action, parameter, value, accepted):
    driver = enabled_driver()
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    result = driver.dispatch(action, {"confirm_motion": True, parameter: value})

    if accepted:
        assert result["state"] == "running"
        worker.return_value.start.assert_called_once()
    else:
        assert parameter in result["error"]
        worker.assert_not_called()


@pytest.mark.parametrize("action", ["nod", "shake", "scan", "reset"])
@pytest.mark.parametrize("args", [{}, {"confirm_motion": False},
                                  {"confirm_motion": "true"}, {"confirm_motion": 1}])
def test_head_gesture_rejects_unconfirmed_motion_before_creating_worker(monkeypatch, action, args):
    bundle = DriverBundle([enabled_driver()])
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    result = bundle.dispatch("head_gesture", {"action": action, **args})

    assert "confirm_motion=true" in result["error"]
    assert "action_id" not in result
    worker.assert_not_called()


def test_head_uses_shared_state_url(monkeypatch):
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
    config = load_config(head.__file__)
    assert HeliosHead(config).url == config["state_url"]
    monkeypatch.setenv("HELIOS_STATE_URL", "")
    assert HeliosHead(config).url == config["state_url"]

    override = "wss://hmi.test:9443/ws"
    monkeypatch.setenv("HELIOS_STATE_URL", override)
    assert HeliosHead(config).url == override


@pytest.mark.parametrize("source", ["config", "environment"])
def test_head_rejects_invalid_state_url_at_startup(monkeypatch, source):
    invalid = "ws://user:password@inex.test/ws"
    monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
    config = dict(TEST_CONFIG)
    if source == "environment":
        monkeypatch.setenv("HELIOS_STATE_URL", invalid)
    else:
        config["state_url"] = invalid
    with pytest.raises(ValueError, match="state_url"):
        HeliosHead(config)


def test_head_gesture_requires_explicit_enable_and_honors_saved_disable(monkeypatch, configured_core):
    driver = HeliosHead(TEST_CONFIG)
    # Core strips sensitive config values when exporting a solution.
    field = driver.get_tool()["configSchema"]["properties"]["head_control"]
    assert not field.get("x-sensitive")
    assert field["default"] == "disabled"
    bundle = DriverBundle([driver])
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    def call(action, **args):
        return bundle.dispatch("head_gesture", {"action": action, **args})

    assert call("start", head_control="enabled") == {
        "state": "ready", "motion_enabled": False,
    }
    assert "error" in call("config", head_control=True)
    for action in head.MOTION_ACTION_PARAMS:
        assert "启用 iNex" in call(action, confirm_motion=True)["error"]
    worker.assert_not_called()
    assert call("config", head_control="enabled")["motion_enabled"]
    assert "confirm_motion=true" in call("nod")["error"]
    action = call("nod", confirm_motion=True)
    assert action["state"] == "running"
    worker.return_value.start.assert_called_once()

    assert call("config", head_control="disabled") == {
        "state": "configured", "motion_enabled": False,
    }
    assert driver.cancelled.is_set()
    assert "启用 iNex" in call("nod", confirm_motion=True)["error"]
    assert call("cancel") == {"state": "cancel_requested"}
    assert call("stop") == {"state": "stopping", "action_id": action["action_id"]}


def test_head_gesture_never_acquires_control_from_another_operator(monkeypatch):
    session = InexHeadSession(None, threading.Event())
    rpc = AsyncMock(return_value={"held": True, "owner_name": "operator"})
    monkeypatch.setattr(session, "rpc", rpc)

    with pytest.raises(RuntimeError, match="operator"):
        asyncio.run(session.acquire_control())
    asyncio.run(session.close())

    rpc.assert_awaited_once_with("session/status", {}, timeout=2)


def failed_acquire_session(reply, *cleanup_frames):
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=[
        {"id": 1, "result": {"held": False, "mine": False}},
        reply, *cleanup_frames,
    ]))
    return InexHeadSession(socket, threading.Event())


@pytest.mark.parametrize("reply, error", [
    (asyncio.TimeoutError(), asyncio.TimeoutError),
    (asyncio.CancelledError(), asyncio.CancelledError),
    ({"id": 2, "result": {"mine": 1}}, head.InexRpcError),
    ({"id": 2, "error": {"code": -1}}, head.InexRpcError),
])
def test_unconfirmed_head_acquire_only_recovers_for_release(reply, error):
    session = failed_acquire_session(
        reply,
        {"id": 3, "result": {"held": True, "mine": True}},
        {"id": 4, "result": {}},
        {"id": 5, "result": {"held": False, "mine": False}},
    )

    async def run():
        try:
            await session.acquire_control()
        finally:
            await session.close()
            await session.close()

    with pytest.raises(error):
        asyncio.run(run())
    calls = [c.args[0] for c in session.socket.send_json.await_args_list]
    assert [c["method"] for c in calls] == [
        "session/status", "session/acquire", "session/status", "session/release", "session/status",
    ]
    assert calls[1]["params"]["force"] is False
    assert not session.owned and not session.pending


@pytest.mark.parametrize("status, error", [
    ({"held": False, "mine": False}, None),
    ({"held": True, "mine": False, "owner_name": "Motus Helios Head"}, "Motus Helios Head"),
    ({"held": True, "mine": False, "owner_name": "operator"}, "operator"),
    ({"held": True}, "HMI"),
    ({"held": False, "mine": True}, "HMI"),
    ({"held": 1, "mine": True}, "HMI"),
    ({"held": True, "mine": 1}, "HMI"),
    (None, "HMI"),
])
def test_late_head_grant_never_authorizes_release_without_current_ownership(status, error):
    session = failed_acquire_session(
        asyncio.TimeoutError(),
        {"id": 2, "result": {"mine": True}},  # Late grant, possibly followed by takeover.
        {"id": 3, "result": status} if status is not None else asyncio.TimeoutError(),
    )
    with pytest.raises(asyncio.TimeoutError):
        asyncio.run(session.acquire_control())
    if error:
        with pytest.raises(RuntimeError, match=error):
            asyncio.run(session.close())
    else:
        asyncio.run(session.close())
    assert [c.args[0]["method"] for c in session.socket.send_json.await_args_list] == [
        "session/status", "session/acquire", "session/status",
    ]
    assert not session.owned and not session.pending


def test_recovered_head_grant_requires_confirmed_release():
    session = failed_acquire_session(
        asyncio.TimeoutError(),
        {"id": 3, "result": {"held": True, "mine": True}},
        {"id": 4, "result": {}},
        {"id": 5, "result": {"held": True, "mine": True}},
    )
    with pytest.raises(asyncio.TimeoutError):
        asyncio.run(session.acquire_control())
    with pytest.raises(RuntimeError, match="未确认 iNex 控制权已释放"):
        asyncio.run(session.close())


def capture_completion(monkeypatch):
    complete = threading.Event()
    sent = []

    async def record(*args, **kwargs):
        sent.append(args)
        complete.set()

    def receipt():
        assert complete.wait(2), "driver did not report completion"
        assert len(sent) == 1
        return sent[0]

    monkeypatch.setattr(head, "notify_completion", record)
    return receipt


def test_mcp_response_precedes_immediate_error_completion(monkeypatch, configured_core):
    driver = enabled_driver()
    bundle = DriverBundle([driver])
    executing_failed = threading.Event()
    completion_sent = threading.Event()
    completions = []
    sent_before_reply = []

    async def fail_execution(*args):
        executing_failed.set()
        raise RuntimeError("Initial feedback rejected")

    async def record_completion(action_id, status, result, **kwargs):
        completions.append((action_id, status, result))
        completion_sent.set()

    class DelayedResponse(io.BytesIO):
        def write(self, body):
            # An immediate execution failure must not overtake this reply.
            assert executing_failed.wait(2)
            sent_before_reply.append(completion_sent.wait(0.1))
            return super().write(body)

    monkeypatch.setattr(driver, "execute", fail_execution)
    monkeypatch.setattr(head, "notify_completion", record_completion)
    handler_type = make_handler(lambda: bundle, "test", "test-driver")
    handler = handler_type.__new__(handler_type)
    body = json.dumps({
        "jsonrpc": "2.0", "id": 1, "method": "tools/call",
        "params": {"name": "head_gesture", "arguments": {"action": "nod", "confirm_motion": True}},
    }).encode()
    handler.path = "/mcp"
    handler.headers = {"Content-Length": str(len(body))}
    handler.rfile = io.BytesIO(body)
    handler.wfile = DelayedResponse()
    handler.send_response = Mock()
    handler.send_header = Mock()
    handler.end_headers = Mock()

    handler.do_POST()

    assert sent_before_reply == [False]
    response = json.loads(handler.wfile.getvalue())
    reply = json.loads(response["result"]["content"][0]["text"])
    assert completion_sent.wait(2)
    assert len(completions) == 1
    action_id, status, result = completions[0]
    assert type(reply["action_id"]) is str
    assert (action_id, status) == (reply["action_id"], "error")
    assert result["error"] == "Initial feedback rejected"


def feedback():
    return {
        "joint/state": {"pos": {key: [0.0] * count for key, count in head.FEEDBACK_AXES.items()}},
        "robot/system_status": {"powered_mask": 8, "profile": 1, "state": 1},
        "safety/estop_status": {"estop_active": False},
        "plan/status": {"global_active": 0, **{
            group: {"planner_state": 0} for group in ("body", "left_arm", "right_arm")
        }},
    }


@pytest.fixture
def reset_feedback(monkeypatch, mock_head_socket):
    readings = feedback()

    async def receive(session, timeout):
        session.state = {k: (time.monotonic(), v) for k, v in readings.items()}

    monkeypatch.setattr(InexHeadSession, "receive", receive)
    return readings


@pytest.mark.parametrize("pitch, powered, after_check, expected, loads", [
    (0.1, False, None, "error", 0),
    (0.1, True, None, "error", 0),
    (0.0, True, 0.1, "error", 0),
    (0.0, True, None, "completed", 2),
    (0.51, True, None, "completed", 1),
])
def test_small_nod_reports_if_all_targets_are_skipped(
    monkeypatch, configured_core, reset_feedback, pitch, powered, after_check, expected, loads,
):
    readings = reset_feedback
    readings[head.JOINT]["pos"]["head"][1] = math.radians(pitch)
    if not powered:
        readings[head.SYSTEM].update(powered_mask=0, state=0)
    sent, targets = [], []
    if after_check is not None:
        # Feedback can change between preflight and the first move.
        async def refresh_pose(session, deadline):
            readings[head.JOINT]["pos"]["head"][1] = math.radians(after_check)

        monkeypatch.setattr(InexHeadSession, "ensure_head_power", refresh_pose)

    async def rpc(session, method, params, **kwargs):
        sent.append(method)
        if method == "session/status":
            return {"mine": session.owned, "held": session.owned}
        if method in ("session/acquire", "session/heartbeat"):
            return {"mine": True}
        if method == "session/release":
            return {}
        if method == "robot/load_joint_waypoints":
            targets.append(params["waypoints"][0]["joints"])
            return {"status": 0}
        if method == "robot/start_joint_waypoint_path":
            readings[head.JOINT]["pos"]["head"] = list(map(math.radians, targets[-1]))
            return {"motion_active": 1}
        raise AssertionError(method)

    monkeypatch.setattr(InexHeadSession, "rpc", rpc)
    monkeypatch.setattr(InexHeadSession, "head_limits", AsyncMock(return_value=head.HEAD_MODEL_LIMITS_DEG))
    driver = enabled_driver()
    complete = capture_completion(monkeypatch)
    action = driver.dispatch("nod", {"confirm_motion": True, "nod_amplitude": 0.51, "cycles": 1})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    action_id, status, result = complete()
    worker.join(timeout=2)
    assert not worker.is_alive() and action_id == action["action_id"]
    assert status == result["state"] == expected
    assert "robot/power_on" not in sent
    assert len(targets) == sent.count("robot/start_joint_waypoint_path") == loads
    assert sent[-2:] == ["session/release", "session/status"]
    if not loads:
        assert "未执行" in result["error"]
    assert driver.dispatch("stop", {}) == {"state": "idle"}


@pytest.mark.parametrize("event, expected, error", [
    ("idle", "completed", None),
    ("stop", "cancelled", None),
    ("estop", "error", "Emergency stop"),
    ("busy", "error", "planner is busy"),
    ("stale", "error", "Missing or stale"),
])
def test_centered_reset_rechecks_feedback_after_limits(
    monkeypatch, configured_core, reset_feedback, event, expected, error,
):
    driver = enabled_driver()
    complete = capture_completion(monkeypatch)
    readings = reset_feedback
    readings[head.SYSTEM].update(powered_mask=0, state=0)
    stops = []

    async def limits(session):
        if event == "stop":
            stops.append(driver.dispatch("stop", {}))
        elif event == "estop":
            readings[head.ESTOP]["estop_active"] = True
        elif event == "busy":
            readings[head.PLAN]["global_active"] = 1
        elif event == "stale":
            session.state[head.JOINT] = (time.monotonic() - 2, readings[head.JOINT])
        return head.HEAD_MODEL_LIMITS_DEG

    monkeypatch.setattr(InexHeadSession, "acquire_control", AsyncMock())
    monkeypatch.setattr(InexHeadSession, "head_limits", limits)
    rpc = AsyncMock()
    monkeypatch.setattr(InexHeadSession, "rpc", rpc)
    action = driver.dispatch("reset", {"confirm_motion": True})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    action_id, status, result = complete()
    worker.join(timeout=2)
    assert not worker.is_alive() and action_id == action["action_id"]
    assert status == result["state"] == expected
    if event == "stop":
        assert stops == [{"state": "stopping", "action_id": action_id}]
    if error:
        assert error in result["error"]
    rpc.assert_not_awaited()


@pytest.mark.parametrize("stage, yaw, minimum, powered, loaded", [
    ("session/heartbeat", -91, -180, False, False),
    ("robot/power_on", -91, -180, False, False),
    ("session/heartbeat", -91, -180, True, False),
    ("robot/load_joint_waypoints", -91, -180, True, True),
    ("session/status", -91, -180, True, True),
    ("session/status", -61, -60, True, True),
])
def test_reset_rechecks_start_range_before_load_and_start(
    monkeypatch, reset_feedback, native_head, stage, yaw, minimum, powered, loaded,
):
    reset_feedback[head.JOINT]["pos"]["head"][0] = math.radians(-30)
    if not powered:
        reset_feedback[head.SYSTEM].update(powered_mask=0, state=0)
    sent = []

    async def rpc(session, method, params, **kwargs):
        sent.append(method)
        if method == "session/status" and not session.owned:
            return {"held": False, "mine": False}
        if method == "robot/get_soft_limits":
            return {"n": 2, "q_min_deg": [minimum, -30], "q_max_deg": [90, 40]}
        if method == "robot/power_on":
            session.state[head.SYSTEM] = (time.monotonic(), feedback()[head.SYSTEM])
        if method in ("robot/start_joint_waypoint_path", "robot/halt"):
            pytest.fail(f"Unexpected motion command: {method}")
        if method == stage and (stage != "session/status" or "robot/load_joint_waypoints" in sent):
            joint = feedback()[head.JOINT]
            joint["pos"]["head"][0] = math.radians(yaw)
            session.state[head.JOINT] = (time.monotonic(), joint)
        return {"mine": True, "held": True, "status": 0, "code": 0}

    monkeypatch.setattr(InexHeadSession, "rpc", rpc)
    with pytest.raises(RuntimeError, match="outside the allowed start range"):
        asyncio.run(enabled_driver().execute([((0, 0), 0)], 25, threading.Event()))
    assert sent.count("robot/power_on") == int(stage == "robot/power_on")
    assert sent.count("robot/load_joint_waypoints") == int(loaded)
    assert "robot/start_joint_waypoint_path" not in sent and "robot/halt" not in sent
    if loaded:
        native_head.stdin.write.assert_called_once_with(b"cancel\n")
    else:
        native_head.stdin.write.assert_not_called()
    assert sent[-2:] == ["session/release", "session/status"]


@pytest.mark.parametrize("condition, message", [
    ("missing", "Missing or stale"),
    ("stale", "Missing or stale"),
    ("estop", "Emergency stop"),
    ("unpowered", "not powered"),
    ("wrong_profile", "关节位置控制"),
    ("busy", "planner is busy"),
])
def test_head_rejects_unsafe_feedback_before_sending_motion(condition, message, monkeypatch):
    session = InexHeadSession(None, threading.Event())
    rpc = AsyncMock()
    monkeypatch.setattr(session, "rpc", rpc)
    now = time.monotonic()
    session.state = {topic: (now, value) for topic, value in feedback().items()}
    if condition == "missing":
        del session.state["joint/state"]
    elif condition == "stale":
        _, value = session.state["joint/state"]
        session.state["joint/state"] = (now - 2, value)
    elif condition == "estop":
        session.state["safety/estop_status"][1]["estop_active"] = True
    elif condition == "unpowered":
        session.state["robot/system_status"][1]["powered_mask"] = 0
    elif condition == "wrong_profile":
        session.state["robot/system_status"][1]["profile"] = 2
    else:
        session.state["plan/status"][1]["global_active"] = 1

    with pytest.raises(RuntimeError, match=message):
        asyncio.run(session.move([0, 5], 0.4))
    rpc.assert_not_awaited()


@pytest.mark.parametrize("group", ["head", "waist", "left_arm", "right_arm"])
def test_head_rejects_boolean_position_feedback_before_sending_motion(group, monkeypatch):
    session = InexHeadSession(None, threading.Event())
    rpc = AsyncMock()
    monkeypatch.setattr(session, "rpc", rpc)
    readings = feedback()
    readings["joint/state"]["pos"][group][0] = True
    now = time.monotonic()
    session.state = {topic: (now, value) for topic, value in readings.items()}

    with pytest.raises(RuntimeError, match="Invalid iNex joint feedback"):
        asyncio.run(session.move([0, 5], 0.4))

    rpc.assert_not_awaited()


def test_body_power_bit_does_not_count_as_head_power():
    # robot_manager_msgs.h, RobotSystemStatus.powered_mask (iNex SDK 1.0.3).
    session = InexHeadSession(None, threading.Event())
    session.state = {key: (time.monotonic(), value) for key, value in feedback().items()}
    status = session.state["robot/system_status"][1]
    status["powered_mask"] = 0b0100
    with pytest.raises(RuntimeError, match="Head is not powered"):
        session.check()
    status["powered_mask"] = 0b1000
    assert session.check() is False


def test_head_rejects_boolean_position_received_with_heartbeat(monkeypatch):
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    readings = feedback()
    now = time.monotonic()
    session.state = {topic: (now, value) for topic, value in readings.items()}

    async def receive_heartbeat(*_):
        readings["joint/state"]["pos"]["waist"][0] = True
        return {"mine": True, "held": True}

    rpc = AsyncMock(side_effect=receive_heartbeat)
    monkeypatch.setattr(session, "rpc", rpc)
    with pytest.raises(RuntimeError, match="Invalid iNex joint feedback"):
        asyncio.run(session.move([0, 5], 0.4))

    assert [call.args[0] for call in rpc.await_args_list] == ["session/heartbeat", "session/status"]
    assert not session.motion_requested


@pytest.mark.parametrize(("topic", "field", "value", "message"), [
    ("robot/system_status", "profile", True, "关节位置控制"),
    ("robot/system_status", "state", True, "未就绪"),
    ("plan/status", "global_active", False, "Unknown planner activity"),
    ("plan/status", "left_arm", {"planner_state": False}, "Unknown or failed planner state"),
    ("plan/status", "head", {"planner_state": False}, "Unknown or failed planner state"),
    ("safety/estop_status", "estop_active", 0.0, "Emergency stop"),
])
def test_head_rejects_malformed_status_before_sending_motion(topic, field, value, message, monkeypatch):
    session = InexHeadSession(None, threading.Event())
    rpc = AsyncMock()
    monkeypatch.setattr(session, "rpc", rpc)
    readings = feedback()
    readings[topic][field] = value
    now = time.monotonic()
    session.state = {name: (now, status) for name, status in readings.items()}

    with pytest.raises(RuntimeError, match=message):
        asyncio.run(session.move([0, 5], 0.4))

    rpc.assert_not_awaited()


@pytest.mark.parametrize("reply", [{"mine": False}, {"ok": False}, {"ok": 1}, {},
                                   {"mine": True, "ok": False}, {"mine": 1}])
def test_invalid_heartbeat_blocks_new_motion(reply):
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    session.state = {key: (time.monotonic(), value) for key, value in feedback().items()}
    session.rpc = AsyncMock(return_value=reply)
    with pytest.raises(RuntimeError, match="控制权"):
        asyncio.run(session.move([0, 5], 0.4))
    session.rpc.assert_awaited_once_with("session/heartbeat", {})
    assert not session.motion_requested


@pytest.mark.parametrize("held", [False, 1, None])
def test_contradictory_ownership_prevents_power_on(held):
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    readings = feedback()
    readings[head.SYSTEM].update(powered_mask=0, state=0)
    session.state = {key: (time.monotonic(), value) for key, value in readings.items()}
    session.rpc = AsyncMock(side_effect=[{"mine": True}, {"held": held, "mine": True}])
    with pytest.raises(RuntimeError, match="控制权已转移"):
        asyncio.run(session.ensure_head_power(time.monotonic() + 5))
    assert not session.owned
    assert [call.args[0] for call in session.rpc.await_args_list] == ["session/heartbeat", "session/status"]


@pytest.mark.parametrize("powered", [False, True])
def test_renewal_without_held_refuses_power_and_loading_and_releases_own_session(powered, native_head):
    # A valid pre-acquire reply does not guarantee later status frames are complete.
    replies = [{"mine": False, "held": False}, {"mine": True}, {"ok": True}, {"mine": True},
               {}, {"mine": False}]
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=[
        {"id": i, "result": result} for i, result in enumerate(replies, 1)
    ]))
    session = InexHeadSession(socket, threading.Event())
    readings = feedback()
    if not powered:
        readings[head.SYSTEM].update(powered_mask=0, state=0)
    session.state = {k: (time.monotonic(), v) for k, v in readings.items()}

    async def attempt():
        await session.acquire_control()
        try:
            with pytest.raises(RuntimeError, match="held"):
                if powered:
                    await session.move([10, 0], 3)
                else:
                    await session.ensure_head_power(time.monotonic() + 5)
        finally:
            await session.close()

    asyncio.run(attempt())
    assert [c.args[0]["method"] for c in socket.send_json.await_args_list] == [
        "session/status", "session/acquire", "session/heartbeat", "session/status",
        "session/release", "session/status",
    ]
    assert not session.owned and not session.pending and not session.motion_requested
    assert session.load_state is None
    native_head.stdin.write.assert_not_called()


def test_missing_held_during_motion_preserves_unconfirmed_stop_warning():
    session = InexHeadSession(None, threading.Event())
    session.owned = session.motion_requested = True
    session.rpc = AsyncMock(side_effect=[{"mine": True}, {"mine": True}])
    with pytest.raises(head.HeadCleanupError, match="未确认头部停止"):
        asyncio.run(session.renew_lease())
    asyncio.run(session.close())
    assert not session.owned
    assert [c.args[0] for c in session.rpc.await_args_list] == ["session/heartbeat", "session/status"]


@pytest.mark.parametrize("heartbeat", [{"status": 0}, {"mine": True}])
@pytest.mark.parametrize("mine", [True, False, 1, None])
def test_head_heartbeat_checks_ownership_before_move(mine, heartbeat):
    replies = [
        {"id": 1, "result": heartbeat},
        {"id": 2, "result": {"held": True} if mine is None else {"mine": mine, "held": True}},
        {"id": 3, "result": {"status": 0}},
        {"id": 4, "result": {"held": True, "mine": True}},
        {"id": 5, "result": {"motion_mode": 1, "motion_active": 1}},
        {"method": head.PLAN, "params": feedback()[head.PLAN]},
        {"method": head.JOINT, "params": feedback()[head.JOINT]},
    ]
    replies[-1]["params"]["pos"]["head"][1] = math.radians(5)
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=replies))
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    session.state = {key: (time.monotonic(), value) for key, value in feedback().items()}
    expected = ["session/heartbeat", "session/status"]
    if mine is True:
        asyncio.run(session.move([0, 5], 25))
        expected.extend(["robot/load_joint_waypoints", "session/status", "robot/start_joint_waypoint_path"])
        assert session.owned
    else:
        with pytest.raises(RuntimeError, match="控制权已转移"):
            asyncio.run(session.move([0, 5], 25))
        assert not session.owned
    assert not session.motion_requested and not session.pending
    assert [call.args[0]["method"] for call in socket.send_json.await_args_list] == expected


@pytest.mark.parametrize("event", ["lost", "broadcast", "missing", "invalid", "timeout",
                                   "stop", "busy", "estop", "invalid_joint"])
def test_head_rechecks_control_and_feedback_between_load_and_start(event, native_head):
    frames = [
        {"id": 1, "result": {"mine": True}},
        {"id": 2, "result": {"held": True, "mine": True}},
        {"id": 3, "result": {"status": 0}},
    ]
    status = {"mine": True, "held": True}
    if event == "lost":
        status["mine"] = False
    elif event == "broadcast":
        frames.append({"method": "session/control", "params": {"mine": False}})
    elif event == "missing":
        del status["held"]
    elif event == "invalid":
        status["mine"] = 1
    elif event == "busy":
        frames.append({"method": head.PLAN, "params": {**feedback()[head.PLAN], "global_active": 1}})
    elif event == "estop":
        frames.append({"method": head.ESTOP, "params": {"estop_active": True}})
    elif event == "invalid_joint":
        frames.append({"method": head.JOINT, "params": {"pos": {}}})
    frames.append({"id": 4, "result": status})
    cancelled = threading.Event()

    async def receive(timeout):
        if socket.send_json.await_count == 4:
            # Subtracting large monotonic timestamps can round up slightly.
            assert 0 < timeout <= head.RPC_TIMEOUT_S + 1e-6
            if event == "stop":
                cancelled.set()
            if event == "timeout":
                raise asyncio.TimeoutError
        return frames.pop(0)

    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=receive))
    session = InexHeadSession(socket, cancelled)
    session.owned = True
    session.queue_host = "inex.test"
    session.state = {k: (time.monotonic(), v) for k, v in feedback().items()}
    with pytest.raises((RuntimeError, asyncio.TimeoutError)):
        asyncio.run(session.move([10, 0], 25))
    assert session.load_state == "loaded" and not session.motion_requested
    assert not session.pending
    if event in ("lost", "broadcast"):
        assert not session.owned
        asyncio.run(session.close())
        native_head.stdin.write.assert_not_called()
    assert [c.args[0]["method"] for c in socket.send_json.await_args_list] == [
        "session/heartbeat", "session/status", "robot/load_joint_waypoints", "session/status",
    ]
    if event in ("timeout", "missing"):
        # A late reply to the timed-out check cannot authorize cancellation.
        frames.extend([
            {"id": 5, "result": {"held": True, "mine": True}},
            {"id": 6, "result": {}}, {"id": 7, "result": {"mine": False}},
        ])
        asyncio.run(session.close())
        assert [c.args[0]["method"] for c in socket.send_json.await_args_list[4:]] == [
            "session/status", "session/release", "session/status",
        ]
        native_head.stdin.write.assert_called_once_with(b"cancel\n")
        assert not frames and session.load_state is None and not session.owned


def test_post_load_status_can_span_a_heartbeat_interval(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(head, "time", clock)
    monkeypatch.setattr(inex_session, "time", clock)
    replies, sent = [], []
    readings = feedback()

    async def send(request):
        method = request["method"]
        sent.append(method)
        if method == "robot/load_joint_waypoints":
            result = {"status": 0}
        elif method == "robot/start_joint_waypoint_path":
            result = {"motion_active": 1, "status": 0}
        else:
            assert method in ("session/heartbeat", "session/status")
            result = {"mine": True, "held": True}
        replies.append({"id": request["id"], "result": result})
        if method == "robot/start_joint_waypoint_path":
            reached = feedback()
            reached[head.JOINT]["pos"]["head"][0] = math.radians(10)
            replies.extend({"method": topic, "params": reached[topic]} for topic in head.TOPICS)

    async def receive(timeout):
        if len(sent) == 4:
            assert sent[-2:] == ["robot/load_joint_waypoints", "session/status"]
            assert timeout == pytest.approx(0.45)
            clock.monotonic.return_value += 0.25
        return replies.pop(0)

    assert head.LEASE_INTERVAL_S == 0.15
    session = InexHeadSession(Mock(send_json=send, receive_json=receive), threading.Event())
    session.state = {k: (0, v) for k, v in readings.items()}
    session.owned = True
    asyncio.run(session.move([10, 0], 25))
    assert sent == ["session/heartbeat", "session/status", "robot/load_joint_waypoints",
                    "session/status", "robot/start_joint_waypoint_path", "session/heartbeat", "session/status"]
    assert not session.pending and not session.motion_requested


def test_scan_dwell_renews_lease_until_operator_takes_over(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 0
    monkeypatch.setattr(head, "time", clock)
    sent = []
    readings = feedback()
    topics = iter(list(readings) * 10)

    class Socket:
        async def send_json(self, message):
            assert message["params"] == {}
            sent.append(message["method"])
            result = {"ok": True} if message["method"] == "session/heartbeat" else {"mine": True, "held": True}
            self.reply = {"id": message["id"], "result": result}

        reply = None

        async def receive_json(self, timeout):
            if self.reply:
                reply, self.reply = self.reply, None
                return reply
            clock.monotonic.return_value += timeout
            if clock.monotonic() >= 2.5:
                return {"method": "session/control", "params": {"mine": False}}
            topic = next(topics)
            return {"method": topic, "params": readings[topic]}

    session = InexHeadSession(Socket(), threading.Event())
    session.owned = True
    session.state = {key: (0, value) for key, value in readings.items()}
    with pytest.raises(RuntimeError, match="控制权已转移"):
        asyncio.run(session.dwell(3))
    asyncio.run(session.close())
    assert not session.owned
    assert len(sent) >= 20
    assert sent == ["session/heartbeat", "session/status"] * (len(sent) // 2)


@pytest.mark.parametrize("condition,match", [
    ("cancel", "cancelled"), ("estop", "Emergency stop"), ("takeover", "控制权已转移"),
    ("busy", "planner became busy"), ("stale", "stale"), ("invalid_joint", "Invalid iNex joint"),
    ("rejected", "rejected"), ("missing_status", "waypoint load"), ("timeout", "timeout"),
])
def test_head_never_starts_an_unconfirmed_or_interrupted_load(condition, match, native_head):
    session = InexHeadSession(Mock(), threading.Event())
    session.owned = True
    session.state = {k: (time.monotonic(), v) for k, v in feedback().items()}
    replies = [{"id": 1, "result": {"mine": True}}, {"id": 2, "result": {"mine": True, "held": True}}]
    if condition == "takeover":
        replies.append({"method": "session/control", "params": {"mine": False}})
    if condition == "estop":
        replies.append({"method": head.ESTOP, "params": {"estop_active": True}})
    if condition == "busy":
        replies.append({"method": head.PLAN, "params": {**feedback()[head.PLAN], "global_active": 1}})
    result = {"rejected": {"status": 1}, "missing_status": {"error_code": 0}}.get(condition, {"status": 0})
    replies.append({"id": 3, "result": result})

    async def send(message):
        if message["method"] != "robot/load_joint_waypoints":
            return
        if condition == "timeout":
            raise TimeoutError("load timeout")
        if condition == "cancel":
            session.cancelled.set()
        if condition == "stale":
            session.state[head.PLAN] = (time.monotonic() - 2, feedback()[head.PLAN])
        if condition == "invalid_joint":
            session.topic_data(head.JOINT)["pos"]["head"][0] = True

    session.socket.send_json = AsyncMock(side_effect=send)
    session.socket.receive_json = AsyncMock(side_effect=replies)
    with pytest.raises((RuntimeError, TimeoutError, head.HeadMotionCancelled), match=match):
        asyncio.run(session.move([-25, 0], 25))
    assert [c.args[0]["method"] for c in session.socket.send_json.await_args_list] == [
        "session/heartbeat", "session/status", "robot/load_joint_waypoints",
    ]
    assert not session.motion_requested and not session.pending

    unconfirmed = condition in {"rejected", "missing_status", "timeout"}
    if condition == "takeover":
        assert not session.owned
        asyncio.run(session.close())
        assert session.socket.send_json.await_count == 3
        return
    session.queue_host = "inex.test"
    cleanup = [] if unconfirmed else [{"held": True, "mine": True}]
    cleanup.extend([{}, {"mine": False}])
    session.socket.receive_json.side_effect = [
        {"id": i, "result": reply} for i, reply in enumerate(cleanup, 4)
    ]
    if unconfirmed:
        with pytest.raises(RuntimeError, match="未确认头部路点已清除"):
            asyncio.run(session.close())
    else:
        asyncio.run(session.close())
        assert session.load_state is None
    if unconfirmed:
        native_head.stdin.write.assert_not_called()
    else:
        native_head.stdin.write.assert_called_once_with(b"cancel\n")
    expected = [] if unconfirmed else [("session/status", {})]
    expected.extend([("session/release", {}), ("session/status", {})])
    assert [(c.args[0]["method"], c.args[0]["params"])
            for c in session.socket.send_json.await_args_list[3:]] == expected


def _plan(seq=4, active=0, part=3, mode=3, state=0, fault=0, index=0, count=1):
    data = bytearray(176)
    struct.pack_into("<QI", data, 0, seq, active)
    struct.pack_into("<6I", data, 56, part, mode, state, fault, index, count)
    return 0, data


@pytest.mark.parametrize("valid_queue", [True, False])
@pytest.mark.parametrize("host, source, inherited, expected_peer", [
    ("192.0.2.5", "192.0.2.5", "", None),
    ("192.0.2.5", "192.0.2.6", "", "test-peer"),
    ("[2001:db8::5]", "2001:db8::5", "", None),
    ("inex.test", None, "", "test-peer"),
    ("192.0.2.5", None, "", "test-peer"),
    ("192.0.2.5", "192.0.2.5", "other-peer", "test-peer"),
])
def test_head_sdk_worker_pins_endpoint_and_selects_peer_before_connect(
        monkeypatch, native_head, host, source, inherited, expected_peer, valid_queue):
    env = {"INEX_MACHINE_ID": "local-client"}
    if inherited:
        env["INEX_PEER_WHITELIST"] = inherited
    monkeypatch.setattr(os, "environ", env)
    route = MagicMock()
    route.__enter__.return_value.getsockname.return_value = (source, 0)
    if source is None:
        route.__enter__.return_value.connect.side_effect = OSError("route unavailable")
    monkeypatch.setattr(socket, "socket", Mock(return_value=route))
    monkeypatch.setattr(ctypes, "CDLL", Mock())
    sdk = Mock()
    monkeypatch.setitem(sys.modules, "inex", sdk)
    client = sdk.Client.return_value

    def connect(timeout_ms):
        assert os.getenv("INEX_CONNECT") == f"tcp/{host}:7447"
        assert os.getenv("INEX_PEER_WHITELIST") == expected_peer
        assert os.getenv("INEX_MACHINE_ID") == "local-client"
        return 0

    client.connect.side_effect = connect
    if valid_queue:
        # Exercise both routes with the real worker handshake and binary decoders.
        monkeypatch.setattr(sys, "stdin", io.StringIO("cancel\n"))
        client.call_rpc.side_effect = [_plan(), (0, bytes(24)), _plan(seq=5, mode=0, count=0)]
        assert head._queue_worker(host) == 0
        assert [c.args[:2] for c in client.call_rpc.call_args_list] == [
            (method, struct.pack("<I", 3)) for method in ("plan/query_status", "plan/cancel", "plan/query_status")
        ]
    else:
        client.call_rpc.return_value = _plan(mode=0, index=8, count=0)
        with pytest.raises(head.InexRpcError, match="planner not confirmed idle"):
            head._queue_worker(host)
        client.call_rpc.assert_called_once_with("plan/query_status", struct.pack("<I", 3), 400)
    client.disconnect.assert_called_once()


@pytest.mark.parametrize("mode", [0, 3])
def test_native_head_cleanup_checks_fresh_readback_without_repeating_cancel(mode):
    client = Mock()
    client.call_rpc.side_effect = [
        _plan(mode=mode), (0, bytes(24)), _plan(mode=0, count=0), _plan(seq=5, mode=0, count=0)]
    authorize = Mock(return_value=True)
    head._clear_head_queue(client, authorize)
    authorize.assert_called_once_with()
    assert [c.args[:2] for c in client.call_rpc.call_args_list] == [
        (name, struct.pack("<I", 3))
        for name in ("plan/query_status", "plan/cancel", "plan/query_status", "plan/query_status")]


@pytest.mark.parametrize("plan", [
    _plan(part=2), _plan(active=1), _plan(state=1), _plan(mode=7), _plan(count=2),
    _plan(index=1), _plan(fault=1), (0, bytes(175)), (2, bytes(176)),
])
def test_native_head_cleanup_rejects_unidentified_queue(plan):
    client = Mock()
    client.call_rpc.return_value = plan
    authorize = Mock()
    with pytest.raises(head.InexRpcError):
        head._clear_head_queue(client, authorize)
    authorize.assert_not_called()
    assert client.call_rpc.call_count == 1


@pytest.mark.parametrize("ack", [
    (2, bytes(24)), (0, bytes(23)), (0, bytes(25)),
    *((0, bytes(4 * i) + b"\x01" + bytes(23 - 4 * i)) for i in range(6)),
])
def test_native_cancel_rejection_or_lost_reply_never_retried(ack):
    client = Mock()
    client.call_rpc.side_effect = [_plan(), ack]
    with pytest.raises(head.InexRpcError):
        head._clear_head_queue(client, lambda: True)
    assert client.call_rpc.call_count == 2


@pytest.mark.parametrize("after", [_plan(mode=0, count=0), _plan(seq=5), _plan(seq=5, count=0)])
def test_native_head_queue_requires_new_idle_empty_snapshot(monkeypatch, after):
    client = Mock()
    client.call_rpc.side_effect = [_plan(), (0, bytes(24)), after]
    clock = Mock()
    clock.monotonic.side_effect = [1, 2]
    monkeypatch.setattr(head, "time", clock)
    with pytest.raises(head.InexRpcError, match="empty"):
        head._clear_head_queue(client, lambda: True)
    assert client.call_rpc.call_count == 3


def test_missing_native_sdk_blocks_power_and_load(timed_session, native_head):
    head.INEX_MACHINE_ID_FILE.unlink()
    with pytest.raises(RuntimeError, match="iNex SDK"):
        asyncio.run(enabled_driver().execute([((0, 12), 0)], 10, threading.Event()))
    timed_session.ensure_head_power.assert_not_awaited()
    timed_session.move.assert_not_awaited()


@pytest.mark.parametrize("failed", ["startup", "cancel", "lost_ack"])
def test_head_queue_cleanup_requires_positive_ack_and_releases(failed, native_head):
    if failed == "startup":
        native_head.stdout.readline.side_effect = [b""]
    elif failed == "lost_ack":
        native_head.stdout.readline.side_effect = [b"ready\n", b""]
    else:
        native_head.wait.return_value = 1
    replies = [{"mine": True, "held": True}] if failed != "startup" else []
    replies.extend([{}, {"mine": False}])

    async def receive(timeout):
        request_id = socket.send_json.await_args.args[0]["id"]
        return {"id": request_id, "result": replies.pop(0)}

    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=receive))
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    session.next_beat = math.inf
    session.load_state = "loaded"
    session.queue_host = "inex.test"
    with pytest.raises(RuntimeError, match="未确认头部路点已清除"):
        asyncio.run(session.close())
    expected = ["session/status"] if failed != "startup" else []
    assert [c.args[0]["method"] for c in socket.send_json.await_args_list] == expected + [
        "session/release", "session/status"]
    assert native_head.stdin.write.call_count == int(failed != "startup")
    assert not session.owned and not session.pending


@pytest.mark.parametrize("status", [
    {"mine": False, "held": True}, {}, {"mine": 1, "held": True},
    {"mine": True, "held": False}, {"mine": True},
])
def test_head_queue_cleanup_cannot_cancel_after_lease_loss(status, native_head):
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value={"id": 1, "result": status}))
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    session.load_state = "loaded"
    session.queue_host = "inex.test"
    with pytest.raises(RuntimeError, match="未确认头部路点已清除"):
        asyncio.run(session.close())
    assert not session.owned
    native_head.stdin.write.assert_not_called()
    assert [c.args[0]["method"] for c in socket.send_json.await_args_list] == ["session/status"]


@pytest.mark.parametrize("reply", [
    {"status": 0, "motion_active": 0}, {"status": 0, "motion_active": True},
    {"status": 0, "motion_active": 1, "motion_mode": 2}, {"motion_active": 1},
    {"motion_mode": 1, "motion_active": 1, "reject_reason": 9},
])
def test_head_uncertain_start_requires_halt_before_release(reply):
    readings = feedback()
    frames = [
        {"id": 1, "result": {"mine": True}}, {"id": 2, "result": {"mine": True, "held": True}},
        {"id": 3, "result": {"status": 0}}, {"id": 4, "result": {"mine": True, "held": True}},
        {"id": 5, "result": reply}, {"id": 6, "result": {"motion_mode": 0, "motion_active": 0}},
        {"method": head.PLAN, "params": readings[head.PLAN]},
        {"method": head.JOINT, "params": readings[head.JOINT]},
        {"method": head.PLAN, "params": readings[head.PLAN]},
        {"method": head.JOINT, "params": readings[head.JOINT]},
        {"id": 7, "result": {}}, {"id": 8, "result": {"mine": False}},
    ]
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=frames))
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    session.state = {k: (time.monotonic(), v) for k, v in readings.items()}
    with pytest.raises(RuntimeError, match="iNex"):
        asyncio.run(session.move([10, 0], 25))
    asyncio.run(session.close())
    assert [c.args[0]["method"] for c in socket.send_json.await_args_list] == [
        "session/heartbeat", "session/status", "robot/load_joint_waypoints", "session/status",
        "robot/start_joint_waypoint_path",
        "robot/halt", "session/release", "session/status",
    ]


def test_five_shakes_run_as_eleven_separate_non_looping_head_paths():
    driver = enabled_driver()
    targets = driver.build_waypoints("shake", head._motion_values("shake", {"cycles": 5}))
    expected = [[-25, 0], [25, 0]] * 5 + [[0, 0]]
    replies = asyncio.Queue()
    loaded, reached, checked = [], [], []

    async def send(message):
        method, params = message["method"], message["params"]
        if method == "session/heartbeat":
            assert params == {}
            result = {"mine": True}
        elif method == "robot/load_joint_waypoints":
            assert reached == loaded
            target = expected[len(loaded)]
            assert params == {"part": 3, "speed_scale": 1.0, "waypoints": [{"joints": target, "blend_deg": 0}]}
            loaded.append(target)
            result = {"status": 0}
        elif method == "session/status":
            checked.append(len(loaded) - len(reached))
            result = {"mine": True, "held": True}
        else:
            assert method == "robot/start_joint_waypoint_path"
            assert params == {"part": 3, "loop": 0}
            result = {"motion_mode": 1, "motion_active": 1}
            frame = feedback()
            frame[head.JOINT]["pos"]["head"] = list(map(math.radians, loaded[-1]))
            for topic, data in frame.items():
                replies.put_nowait({"method": topic, "params": data})
        replies.put_nowait({"id": message["id"], "result": result})

    async def receive(timeout):
        return replies.get_nowait()

    async def run():
        session = InexHeadSession(Mock(send_json=send, receive_json=receive), threading.Event())
        session.owned = True
        session.state = {k: (time.monotonic(), v) for k, v in feedback().items()}
        for target, _ in targets:
            await session.move(list(target), 25)
            assert not session.motion_requested
            reached.append(list(target))

    asyncio.run(run())
    assert loaded == reached == expected
    assert checked == [0, 1] * len(expected)


@pytest.mark.parametrize("mode,active", [(0, 0), (0, 1), (1, 1)])
def test_head_halt_waits_for_post_brake_feedback(mode, active):
    idle = feedback()
    settling = feedback()
    settling[head.JOINT]["pos"]["head"][0] = math.radians(2)
    frames = [
        {"id": 1, "result": {"motion_mode": mode, "motion_active": active}},
        {"method": head.JOINT, "params": idle[head.JOINT]},
        {"method": head.PLAN, "params": {"global_active": 1, "head": {"planner_state": 2}}},
        {"method": head.JOINT, "params": settling[head.JOINT]},
        {"method": head.PLAN, "params": idle[head.PLAN]},
        {"method": head.JOINT, "params": settling[head.JOINT]},
        {"method": head.PLAN, "params": idle[head.PLAN]},
        {"method": head.JOINT, "params": idle[head.JOINT]},
        {"method": head.PLAN, "params": idle[head.PLAN]},
        {"method": head.JOINT, "params": idle[head.JOINT]},
    ]
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=frames))
    session = InexHeadSession(socket, threading.Event())
    session.owned = session.motion_requested = True
    session.next_beat = math.inf
    session.state = {key: (time.monotonic(), value) for key, value in idle.items()}
    asyncio.run(session.halt())
    assert socket.receive_json.await_count == len(frames)
    assert socket.send_json.await_args.args[0]["params"] == {"part": 3, "brake_level": 0}


@pytest.mark.parametrize("fields", [
    {"motion_mode": 0}, {"motion_active": 0}, {"motion_mode": False, "motion_active": 0},
    {"motion_mode": 0, "motion_active": False}, {"motion_mode": 0, "motion_active": 2},
    {"motion_mode": 2, "motion_active": 1}, {"motion_mode": 1, "motion_active": True},
    {"motion_mode": 1, "motion_active": 1, "status": 1},
    {"motion_mode": 1, "motion_active": 0}, {"motion_mode": 0, "motion_active": 0, "reject_reason": 9},
    {"motion_mode": 0, "motion_active": 0, "status": 1},
    {"motion_mode": 0, "motion_active": 0, "code": 42},
])
def test_head_halt_rejects_unconfirmed_or_failed_legacy_reply(fields):
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value={"id": 1, "result": fields}))
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    with pytest.raises(head.InexRpcError, match="robot/halt"):
        asyncio.run(session.request_halt())


def test_head_halt_rechecks_joint_freshness_after_braking():
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    session.rpc = AsyncMock(return_value={"motion_mode": 0, "motion_active": 0})
    samples = iter([head.FEEDBACK_MAX_AGE_S + 1, 0, 0])

    async def receive(_):
        now = time.monotonic()
        session.state[head.PLAN] = (now, feedback()[head.PLAN])
        session.state[head.JOINT] = (now - next(samples), feedback()[head.JOINT])

    session.receive = AsyncMock(side_effect=receive)
    asyncio.run(session.halt())
    assert session.receive.await_count == 3


@pytest.mark.parametrize("active_plan", [False, True])
def test_halt_cannot_use_cached_idle_feedback(monkeypatch, caplog, active_plan):
    clock = Mock()
    clock.monotonic.side_effect = [0, 0.1, 0.2, 2.1, 2.2, 4.1] if active_plan else [0, 0.1, 2.1, 4.1]
    monkeypatch.setattr(head, "time", clock)
    session = InexHeadSession(None, threading.Event())
    session.owned = session.motion_requested = True
    session.state = {key: (0, value) for key, value in feedback().items()}
    session.rpc = AsyncMock(side_effect=[{"motion_mode": 1, "motion_active": 1}, {}, {"mine": False}])

    async def receive(_):
        if active_plan:
            session.state[head.PLAN] = (0.1, {"global_active": 1})
            session.state[head.JOINT] = (0.1, feedback()[head.JOINT])

    session.receive = AsyncMock(side_effect=receive)
    with pytest.raises(RuntimeError, match="未确认头部停止"):
        asyncio.run(session.close())
    assert session.receive.await_count == 2
    assert "未确认头部规划器停止" in caplog.text
    assert [call.args for call in session.rpc.await_args_list] == [
        ("robot/halt", {"part": 3, "brake_level": 0}), ("session/release", {}), ("session/status", {}),
    ]


def test_head_start_and_halt_use_controller_deadlines_without_slowing_heartbeat():
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    readings = feedback()
    session.state = {topic: (time.monotonic(), data) for topic, data in readings.items()}

    async def reply(method, params, timeout=None):
        if method == "session/heartbeat":
            assert timeout is None and session.rpc_timeout == 0.45
            return {"mine": True}
        if method == "robot/load_joint_waypoints":
            assert timeout is None
            assert params == {"part": 3, "waypoints": [{"joints": [25, 0], "blend_deg": 0}], "speed_scale": 1.0}
            return {"status": 0}
        if method == "session/status":
            assert timeout is None and session.rpc_timeout == 0.45
            return {"mine": True, "held": True}
        assert timeout == 2
        if method == "robot/start_joint_waypoint_path":
            assert params == {"part": 3, "loop": 0}
            readings[head.JOINT]["pos"]["head"][0] = math.radians(25)
            session.state = {topic: (time.monotonic(), data) for topic, data in readings.items()}
            return {"motion_active": 1}
        assert method == "robot/halt"
        return {"status": 0}

    session.rpc = AsyncMock(side_effect=reply)
    asyncio.run(session.move([25, 0], 25))
    asyncio.run(session.request_halt())
    assert [call.args[0] for call in session.rpc.await_args_list] == [
        "session/heartbeat", "session/status", "robot/load_joint_waypoints", "session/status",
        "robot/start_joint_waypoint_path", "robot/halt",
    ]


def test_head_cannot_release_a_teaching_admission_or_a_plain_id():
    driver = enabled_driver()
    teach = AcceptedTeachAction("point2point_teach")
    motion = ActionId("head-id")
    driver.active_id = str(motion)
    driver.response_sent(teach)
    driver.response_sent(str(motion))
    driver.response_sent(ActionId("unrelated-id"))
    assert not driver._response_sent.is_set()
    driver.response_sent(motion)
    driver.response_sent(motion)
    assert driver._response_sent.is_set()
    assert not teach.written.done()


def test_slow_power_reply_is_not_lost_during_heartbeat():
    socket = Mock()
    socket.send_json = AsyncMock()
    socket.receive_json = AsyncMock(side_effect=[
        {"id": 1, "result": {"code": 0}},
        {"id": 2, "result": {"mine": True}},
        {"id": 3, "result": {"mine": True, "held": True}},
    ])
    session = InexHeadSession(socket, threading.Event())
    session.owned = True
    assert asyncio.run(session.rpc("robot/power_on", {"group": 4})) == {"code": 0}
    assert [call.args[0]["method"] for call in socket.send_json.await_args_list] == [
        "robot/power_on", "session/heartbeat", "session/status",
    ]
    assert not session.pending


@pytest.mark.parametrize("reason", ["iNex planner is busy", "Missing or stale iNex feedback"])
def test_rejected_gesture_does_not_fail_later_teardown(monkeypatch, configured_core, timed_session, reason):
    driver = enabled_driver()
    complete = capture_completion(monkeypatch)
    timed_session.check.side_effect = RuntimeError(reason)
    action = driver.dispatch("nod", {"confirm_motion": True})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    action_id, status, result = complete()
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert (action_id, status, result["error"]) == (action["action_id"], "error", reason)
    timed_session.move.assert_not_awaited()
    for _ in range(2):
        assert driver.dispatch("info", {})["state"] == "ready"
        assert driver.dispatch("stop", {}) == {"state": "idle"}
    timed_session.check.side_effect = None
    complete = capture_completion(monkeypatch)
    retry = driver.dispatch("reset", {"confirm_motion": True})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    driver.response_sent(str(retry["action_id"]))
    assert not driver._response_sent.is_set()
    driver.response_sent(retry["action_id"])
    assert complete()[:2] == (retry["action_id"], "completed")
    worker.join(timeout=2)
    assert not worker.is_alive()
    timed_session.move.assert_not_awaited()


@pytest.mark.parametrize("failure", [None, "halt", "release"])
def test_stop_stays_pending_through_lease_release_and_acp(
    monkeypatch, configured_core, mock_head_socket, failure,
):
    gate = threading.Lock()
    driver = enabled_driver(motion_gate=gate)
    session = InexHeadSession(None, threading.Event())
    session.owned = True
    session.acquire_control = AsyncMock()
    session.fresh = Mock(return_value=True)
    session.check = Mock(return_value=False)
    session.head_angles_deg = Mock(return_value=[0, 0])
    session.head_limits = AsyncMock(return_value=head.HEAD_MODEL_LIMITS_DEG)
    session.ensure_head_power = AsyncMock()
    monkeypatch.setattr(head, "InexHeadSession", lambda *_: session)
    snapshots = {}

    def observe(phase):
        snapshots[phase] = (
            driver.dispatch("stop", {}), driver.dispatch("info", {}), gate.locked(),
            driver.dispatch("reset", {"confirm_motion": True}),
        )
        if phase in ("release", "acp"):
            snapshots[phase + "_cancel"] = driver.dispatch("cancel", {})

    async def move(*args):
        session.motion_requested = True
        observe("moving")
        raise head.HeadMotionCancelled("Head action cancelled")

    async def halt():
        observe("braking")
        if failure == "halt":
            raise TimeoutError()

    async def release():
        # Sample inside the pending RPC, independent of wall clock and CI load.
        observe("release")
        if failure == "release":
            raise TimeoutError()

    async def notify(action_id, status, result, **kwargs):
        observe("acp")
        snapshots["outcome"] = (action_id, status, result)

    session.move, session.halt, session.release_lease = move, halt, release
    monkeypatch.setattr(head, "notify_completion", notify)
    action = driver.dispatch("nod", {"confirm_motion": True, "cycles": 1})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    worker.join(timeout=2)
    assert not worker.is_alive()
    action_id, status, result = snapshots["outcome"]
    assert action_id == action["action_id"]
    assert status == ("error" if failure else "cancelled")
    for phase in ("moving", "braking", "release", "acp"):
        stop, info, locked, retry = snapshots[phase]
        assert locked == (phase != "acp")
        assert "already running" in retry["error"]
        if phase in ("release", "acp"):
            assert snapshots[phase + "_cancel"] == stop
        if ((failure == "halt" and phase in ("release", "acp"))
                or (failure == "release" and phase == "acp")):
            assert stop["state"] == info["state"] == "error"
        else:
            for reply in (stop, info):
                # Core only polls info after running/stopping. An idle reply
                # here would hide a later release failure from the canvas.
                assert reply["state"] == "stopping"
                if phase in ("release", "acp"):
                    assert reply["cleanup_pending"] is True
                assert type(reply["action_id"]) is str and reply["action_id"] == action_id
    if failure:
        assert driver.dispatch("stop", {}) == {"state": "error", "error": result["error"]}
        assert driver.dispatch("info", {})["error"] == result["error"]
        assert result["error"] in driver.dispatch("nod", {"confirm_motion": True})["error"]
    else:
        assert driver.dispatch("stop", {}) == {"state": "idle"}
        assert driver.dispatch("info", {})["state"] == "ready"


@pytest.mark.parametrize(("interrupt", "power_case"), [
    (None, "already_powered"),
    ("stop", "already_powered"),
    ("stop_after_load", "already_powered"),
    ("cancel_rejected", "already_powered"),
    ("halt_rejected", "already_powered"),
    ("halt_timeout", "already_powered"),
    ("halt_bad_status", "already_powered"),
    ("transfer_before_return", "already_powered"),
    ("transfer", "already_powered"),
    ("transfer_during_scan", "already_powered"),
    ("on_interrupt_motion", "already_powered"),
    ("on_interrupt_all", "already_powered"),
    (None, "unpowered"),
    (None, "rejected"),
    (None, "missing_power_code"),
    (None, "estop_on_power"),
    (None, "outside_limits"),
    (None, "boolean_position"),
])
@pytest.mark.parametrize("release_error", [None, "timeout", "rpc_error", "still_held", "missing_mine"])
def test_head_socket_execution_reports_terminal_state_and_releases(
    monkeypatch, caplog, configured_core, interrupt, power_case, release_error, native_head,
):
    monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
    driver = enabled_driver()
    complete = capture_completion(monkeypatch)
    motions = []
    stops = []
    sent = []

    def native_write(command):
        assert command == b"cancel\n"
        assert not motions and driver.dispatch("info", {})["state"] == "stopping"
        sent.append("plan/cancel")

    native_head.stdin.write.side_effect = native_write
    native_head.wait.return_value = int(interrupt == "cancel_rejected")
    readings = feedback()
    expects_power = power_case in {"unpowered", "rejected", "missing_power_code", "estop_on_power"}
    if power_case != "already_powered":
        # A different servo group is already on. Automatic power must target the head only.
        readings["robot/system_status"].update(powered_mask=1, state=0)
    if power_case == "boolean_position":
        readings["joint/state"]["pos"]["left_arm"][0] = True
    power_confirmed = False

    class Socket:
        def __init__(self):
            self.pending = []

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return None

        async def send_json(self, message):
            method = message["method"]
            params = message["params"]
            sent.append(method)
            if method == "subscribe":
                self.pending.extend({"method": topic, "params": readings[topic]} for topic in params)
                return

            result = {}
            if method == "session/status":
                result = {"held": False, "mine": False}
                if "session/acquire" in sent and "session/release" not in sent:
                    result = {"held": True, "mine": True}
                    if interrupt == "transfer_before_return" and sent.count("robot/load_joint_waypoints") == 2:
                        result["mine"] = False
                if "session/release" in sent:
                    if release_error == "still_held":
                        result = {"held": True, "mine": True}
                    elif release_error == "missing_mine":
                        result = {"held": False}
            elif method == "session/acquire":
                assert params == {"name": "Motus Helios Head", "force": False}
                result = {"mine": True}
            elif method == "robot/get_soft_limits":
                assert params == {"part": 3}
                upper_pitch = 8 if power_case == "outside_limits" else 40
                result = {"status": 0, "n": 2, "q_min_deg": [-90, -30],
                          "q_max_deg": [90, upper_pitch]}
            elif method == "robot/power_on":
                assert params == {"group": 4}
                assert expects_power
                result = {"code": 7001 if power_case == "rejected" else 0}
                if power_case == "missing_power_code":
                    result = {"status": 0}
                self.pending.append({"id": message["id"], "result": result})
                if power_case == "unpowered":
                    self.pending.append({"method": "robot/system_status",
                                         "params": {"powered_mask": 9, "profile": 1, "state": 1}})
                elif power_case == "estop_on_power":
                    self.pending.insert(0, {"method": "safety/estop_status",
                                            "params": {"estop_active": True}})
                return
            elif method == "session/heartbeat":
                assert params == {}
                result = {"mine": True, "ok": True}
            elif method == "robot/halt":
                assert params == {"part": 3, "brake_level": 0}
                if interrupt == "halt_timeout":
                    raise asyncio.TimeoutError()
                if interrupt == "halt_rejected":
                    self.pending.append({"id": message["id"], "error": {"code": -32601}})
                    return
                status = 1 if interrupt == "halt_bad_status" else 0
                self.pending.append({"id": message["id"], "result": {"status": status}})
                for topic in ("plan/status", "joint/state") * 2:
                    self.pending.append({"method": topic, "params": readings[topic]})
                return
            elif method == "session/release":
                assert params == {}
                if interrupt == "stop_after_load":
                    assert "plan/cancel" in sent
                    info = driver.dispatch("info", {})
                    assert info["state"] == "stopping" and info["cleanup_pending"] is True
                    assert info["action_id"] == stops[0]["action_id"]
                elif interrupt == "cancel_rejected":
                    assert "未确认头部路点已清除" in driver.dispatch("info", {})["error"]
                # The HMI can notify loss of ownership before acknowledging release.
                self.pending.append({"method": "session/control", "params": {"mine": False}})
                if release_error == "timeout":
                    raise asyncio.TimeoutError()
                if release_error == "rpc_error":
                    self.pending.append({"id": message["id"], "error": {"code": -32000}})
                    return
            elif method == "robot/load_joint_waypoints":
                assert set(params) == {"part", "waypoints", "speed_scale"}
                assert params["part"] == 3
                assert params["speed_scale"] == (0.12 if interrupt == "transfer_during_scan" else 0.4)
                assert power_case == "already_powered" or power_confirmed
                waypoint, = params["waypoints"]
                assert waypoint["blend_deg"] == 0
                self.loaded = waypoint["joints"]
                result = {"status": 0}
                if interrupt in ("stop_after_load", "cancel_rejected"):
                    stops.append(driver.dispatch("stop", {}))
            elif method == "robot/start_joint_waypoint_path":
                assert params == {"part": 3, "loop": 0}
                motions.append(self.loaded)
                self.loaded = None
                result = {"motion_active": 1, "status": 0}
                if interrupt == "transfer_during_scan" and len(motions) == 2:
                    # On the measured scan, control changed after start was
                    # acknowledged and before the second segment reached zero.
                    self.pending.append({"id": message["id"], "result": result})
                    self.pending.append({"method": head.PLAN, "params": {**readings[head.PLAN], "global_active": 1}})
                    self.pending.append({"method": "session/control", "params": {"mine": False}})
                    return
                if interrupt and interrupt not in ("transfer_before_return", "transfer_during_scan"):
                    schema = driver.get_tool()["inputSchema"]
                    assert "nod" in schema["x-completion"]["actions"]
                    if interrupt == "transfer":
                        self.pending.append({"method": "session/control", "params": {"mine": False}})
                    elif interrupt.startswith("halt_") or interrupt == "stop":
                        stops.append(driver.dispatch("stop", {}))
                        assert driver.dispatch("info", {})["state"] == "stopping"
                    else:
                        # Core dispatches the system hook directly while the motion is pending.
                        binding = schema["x-hooks"][interrupt]
                        assert binding == {"action": "cancel"}
                        assert driver.dispatch(binding["action"], {}) == {
                            "state": "cancel_requested",
                        }
                else:
                    reading = readings["joint/state"]
                    reading["pos"]["head"] = list(map(math.radians, motions[-1]))
                    self.pending.append({"method": head.PLAN, "params": readings[head.PLAN]})
                    self.pending.append({"method": "joint/state", "params": reading})
            else:
                pytest.fail(f"Unexpected iNex method {method}")
            self.pending.append({"id": message["id"], "result": result})

        async def receive_json(self, timeout):
            nonlocal power_confirmed
            response = self.pending.pop(0)
            if isinstance(response, Exception):
                raise response
            if response.get("method") == "robot/system_status" and response["params"]["powered_mask"] == 9:
                power_confirmed = True
            return response

    class Client:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return None

        async def ws_connect(self, url):
            assert url == TEST_CONFIG["state_url"]
            return Socket()

    monkeypatch.setattr(head.aiohttp, "ClientSession", Client)
    if interrupt == "transfer_during_scan":
        monkeypatch.setattr(InexHeadSession, "dwell", AsyncMock())
        result = driver.dispatch("scan", {"cycles": 1, "speed": 3, "scan_amplitude": 10,
                                          "scan_hold": 2, "confirm_motion": True})
    else:
        result = driver.dispatch("nod", {"cycles": 1, "speed": 10, "confirm_motion": True})
    worker = driver.worker
    driver.response_sent(result["action_id"])
    action_id, status, receipt = complete()
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert result["state"] == "running"
    assert action_id == result["action_id"]
    failure = {"rejected": "上电失败", "missing_power_code": "未确认上电", "estop_on_power": "Emergency stop",
               "outside_limits": "超出 iNex 允许范围",
               "boolean_position": "Invalid iNex joint feedback"}.get(power_case)
    if interrupt in ("transfer", "transfer_before_return", "transfer_during_scan"):
        assert status == receipt["state"] == "error"
        assert "控制权已转移" in receipt["error"]
        assert driver.dispatch("stop", {}) == {"state": "error", "error": receipt["error"]}
        assert driver.dispatch("info", {})["error"] == receipt["error"]
        assert receipt["error"] in driver.dispatch("reset", {"confirm_motion": True})["error"]
        if interrupt == "transfer_before_return":
            assert "未确认头部路点已清除" in receipt["error"]
            assert sent[-2:] == ["robot/load_joint_waypoints", "session/status"]
        else:
            assert "未确认头部停止" in receipt["error"]
            assert sent[-1] == "robot/start_joint_waypoint_path"
        if interrupt == "transfer_during_scan":
            assert motions == [[10, 0], [0, 0]]
            assert sent.count("robot/load_joint_waypoints") == 2
            assert driver.dispatch("info", {})["completion_failed"] is False
            assert receipt["error"] in driver.dispatch("start", {})["error"]
            assert driver.dispatch("stop", {})["state"] == "error"
        else:
            assert motions == [[0, 12]]
        native_head.stdin.write.assert_not_called()
        return
    if stops:
        assert stops == [{"state": "stopping", "action_id": action_id}]
        assert type(stops[0]["action_id"]) is str
        halt_failed = interrupt.startswith("halt_")
        final = driver.dispatch("stop", {})
        if halt_failed or release_error or interrupt == "cancel_rejected":
            assert final == {"state": "error", "error": receipt["error"]}
        else:
            assert final == {"state": "idle"}
        if halt_failed:
            assert "未确认头部停止" in receipt["error"]
            assert "robot/halt failed" in caplog.text
        if interrupt == "cancel_rejected":
            assert "未确认头部路点已清除" in receipt["error"]
            assert "plan/cancel failed" in caplog.text
            # The head is centered. A no-op reset cannot prove the queue is empty.
            before = sent.copy()
            for mode in ("disabled", "enabled"):
                driver.dispatch("config", {"head_control": mode})
            start = driver.dispatch("start", {})
            assert start["state"] == "ready"
            assert receipt["error"] in start["error"]
            callback = Mock()
            monkeypatch.setattr(head, "completion_callback", callback)
            for action in ("reset", "nod", "shake", "scan"):
                refused = driver.dispatch(action, {"confirm_motion": True})
                assert "action_id" not in refused and receipt["error"] in refused["error"]
                assert "重启驱动" in refused["error"]
            callback.assert_not_called()
            for action in ("info", "stop", "cancel"):
                assert driver.dispatch(action, {})["error"] == receipt["error"]
            assert sent == before and driver.worker is None
    if release_error:
        assert "控制权已释放" in receipt["error"]
        assert "release failed" in caplog.text
    expected = "cancelled" if interrupt else "completed"
    if release_error or failure or interrupt == "cancel_rejected" or (interrupt and interrupt.startswith("halt_")):
        expected = "error"
    assert status == receipt["state"] == expected
    queue_only = interrupt in ("stop_after_load", "cancel_rejected")
    assert sent.count("plan/cancel") == int(queue_only)
    if failure:
        assert failure in receipt["error"]
        assert not motions
    elif queue_only:
        assert not motions
        i = sent.index("robot/load_joint_waypoints")
        assert sent[i:i + 4] == ["robot/load_joint_waypoints", "session/status", "plan/cancel", "session/release"]
    else:
        assert motions == ([[0, 12]] if interrupt else [[0, 12], [0, 0]])
    assert sent.count("robot/power_on") == int(expects_power)
    assert ("robot/halt" in sent) is bool(interrupt and not queue_only)
    if release_error in ("timeout", "rpc_error"):
        assert sent[-1] == "session/release"
    else:
        assert sent[-2:] == ["session/release", "session/status"]


@pytest.mark.parametrize("failure", ["http", "missing", "invalid", "empty"])
def test_invalid_core_configuration_prevents_motion_but_not_cancel(
    failure, monkeypatch, tmp_path, configured_core,
):
    driver = enabled_driver()
    if failure == "http":
        monkeypatch.setenv("AGENT_CORE_URL", "http://127.0.0.1:15678")
    else:
        path = tmp_path / "bad.pem"
        if failure == "invalid":
            path.write_text("not a certificate")
        monkeypatch.setenv("AGENT_CORE_CA_CERT", "" if failure == "empty" else str(path))
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)
    assert "AGENT_CORE_CA_CERT" in driver.dispatch("nod", {"confirm_motion": True})["error"]
    worker.assert_not_called()
    assert driver.dispatch("cancel", {}) == {"state": "idle", "reason": "no_active_motion"}


def test_head_completion_rejects_untrusted_peer_then_accepts_mounted_cert(monkeypatch, core_cert, tmp_path):
    from aiohttp import web

    other_cert = make_cert(tmp_path)

    async def exercise():
        received = []

        async def complete(request):
            body = await request.json()
            received.append(body["action_id"])
            if body["action_id"] == "redirect":
                raise web.HTTPFound("/other")
            return web.json_response({"ok": True, "action_id": body["action_id"]})

        async def other(request):
            received.append("redirect followed")
            return web.json_response({"ok": True, "action_id": "redirect"})

        app = web.Application()
        app.router.add_post("/api/acp/complete", complete)
        app.router.add_get("/other", other)
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(core_cert, core_cert.with_suffix(".key"))
        runner = web.AppRunner(app)
        await runner.setup()
        try:
            await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=tls).start()
            monkeypatch.setenv("AGENT_CORE_URL", f"https://127.0.0.1:{runner.addresses[0][1]}")
            monkeypatch.setattr(head, "ACP_ATTEMPTS", 1)
            monkeypatch.setenv("AGENT_CORE_CA_CERT", str(other_cert))
            with pytest.raises(head.aiohttp.ClientConnectorCertificateError):
                await head.completion_callback()("untrusted", "error", {})
            assert not received
            monkeypatch.setenv("AGENT_CORE_CA_CERT", str(core_cert))
            with pytest.raises(RuntimeError, match="HTTP 302"):
                await head.completion_callback()("redirect", "completed", {})
            await head.completion_callback()("trusted", "completed", {})
            assert received == ["redirect", "trusted"]
        finally:
            await runner.cleanup()

    asyncio.run(exercise())


@pytest.mark.parametrize("host", ["127.0.0.1", "core.example"])
@pytest.mark.parametrize("use_default", [True, False])
def test_completion_retries_until_core_acknowledges_the_same_action(
    monkeypatch, host, use_default, core_cert, configured_core,
):
    monkeypatch.setenv("AGENT_CORE_URL", f"https://{host}:15678/")
    if use_default:
        monkeypatch.delenv("AGENT_CORE_CA_CERT")
    contexts = []
    create_context = ssl.create_default_context

    def make_context(cafile):
        contexts.append(cafile)
        return create_context(cafile=str(core_cert))

    monkeypatch.setattr(ssl, "create_default_context", make_context)
    monkeypatch.setattr(head.asyncio, "sleep", AsyncMock())
    captured = []
    replies = iter([
        (503, {}), (200, {"ok": True, "action_id": "another"}),
        (200, {"ok": True, "action_id": "head_gesture_test"}),
    ])

    class Response:
        def __init__(self):
            self.status, self.body = next(replies)

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return None

        async def json(self):
            return self.body

    class Client:
        def __init__(self, timeout):
            assert timeout.total == 3

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return None

        def post(self, url, **kwargs):
            captured.append((url, kwargs))
            return Response()

    monkeypatch.setattr(head.aiohttp, "ClientSession", Client)
    asyncio.run(head.completion_callback()("head_gesture_test", "error", {"error": "Head is not powered"}))

    assert len(captured) == 3
    assert contexts == ["/run/helios-core-ca/cert.pem" if use_default else str(core_cert)]
    expected = {
        "action_id": "head_gesture_test", "status": "error",
        "result": {"error": "Head is not powered"}, "tool": "head_gesture",
    }
    for url, options in captured:
        assert url == f"https://{host}:15678/api/acp/complete"
        assert options["ssl"].verify_mode == ssl.CERT_REQUIRED
        assert options["ssl"].check_hostname is False
        assert options["allow_redirects"] is False
        assert {key: value for key, value in options["json"].items() if key != "ts"} == expected


class UnprintableError(Exception):
    def __str__(self):
        raise ValueError("formatting failed")


@pytest.mark.parametrize("failure, expected", [
    (OSError("device\x00 unavailable\r\n\x1b[31mcheck cable\x1b[0m"),
     "OSError: device unavailable check cable"),
    (AttributeError("missing field " + "x" * 300), "AttributeError: missing field " + "x" * 166),
    (OSError(), "OSError"),
    (UnprintableError(), "UnprintableError"),
])
def test_unexpected_head_failure_reports_one_bounded_diagnostic(
    monkeypatch, configured_core, caplog, failure, expected,
):
    driver = enabled_driver()
    monkeypatch.setattr(driver, "execute", AsyncMock(side_effect=failure))
    complete = capture_completion(monkeypatch)
    action = driver.dispatch("nod", {"confirm_motion": True})
    worker = driver.worker
    driver.response_sent(action["action_id"])
    action_id, status, result = complete()
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert action_id == action["action_id"]
    assert status == result["state"] == "error"
    assert result["error"] == expected
    assert [r.getMessage() for r in caplog.records if r.name == head.logger.name] == [
        f"Head action {action_id} failed: {expected}",
    ]
    assert driver.dispatch("stop", {}) == {"state": "idle"}
    assert driver.dispatch("info", {})["state"] == "ready"


@pytest.mark.parametrize("reply_written", [True, False])
def test_unconfirmed_completion_blocks_next_motion(monkeypatch, capsys, reply_written):
    driver = enabled_driver()
    execute = AsyncMock()
    notify = AsyncMock(side_effect=RuntimeError("Agent Core did not acknowledge the action ID"))
    monkeypatch.setattr(driver, "execute", execute)
    cancelled = threading.Event()
    action_id = "head_gesture_test"
    driver.active_id = action_id
    if reply_written:
        driver.response_sent(ActionId(action_id))
    else:
        monkeypatch.setattr(head, "MCP_RESPONSE_TIMEOUT_SECONDS", 0)
    driver.run_action(action_id, [], 25, {}, cancelled, notify, action="reset")
    if reply_written:
        notify.assert_awaited_once_with("head_gesture_test", "completed", {"state": "completed"})
        reason = "did not acknowledge"
    else:
        notify.assert_not_awaited()
        reason = "MCP response hook did not release"
    log = capsys.readouterr().out
    assert "failed for head_gesture_test" in log and reason in log

    assert "回执未获 Core 确认" in driver.dispatch("nod", {"confirm_motion": True})["error"]
    assert driver.dispatch("stop", {}) == {"state": "idle"}
    for mode in ("disabled", "enabled"):
        driver.dispatch("config", {"head_control": mode})
        for action in ("start", "info"):
            reply = driver.dispatch(action, {})
            assert reply["state"] == ("ready" if action == "start" else "error")
            assert reply["completion_failed"]
            assert "重启驱动" in reply["error"]
    assert "回执未获 Core 确认" in driver.dispatch("reset", {"confirm_motion": True})["error"]
    assert enabled_driver().dispatch("info", {})["completion_failed"] is False
    execute.assert_awaited_once()


@pytest.mark.parametrize("failure", [TypeError("invalid reply"), KeyError("ok"), asyncio.CancelledError()])
def test_callback_exception_keeps_motion_blocked(monkeypatch, capsys, failure):
    driver = enabled_driver()
    monkeypatch.setattr(driver, "execute", AsyncMock())
    action_id = "head_gesture_bad_ack"
    driver.active_id = action_id
    driver.response_sent(ActionId(action_id))
    driver.run_action(action_id, [], 25, {}, threading.Event(), AsyncMock(side_effect=failure), action="reset")

    assert type(failure).__name__ in capsys.readouterr().out
    assert driver.dispatch("info", {})["completion_failed"] is True
    assert driver.dispatch("start", {})["state"] == "ready"
    assert driver.dispatch("start", {})["completion_failed"] is True
    assert "回执未获 Core 确认" in driver.dispatch("nod", {"confirm_motion": True})["error"]


def test_lost_completion_does_not_hide_unconfirmed_stop():
    driver = enabled_driver()
    driver.completion_failed = True
    driver.last_error = "未确认头部停止"
    for action in ("start", "info"):
        reply = driver.dispatch(action, {})
        assert reply["state"] == ("ready" if action == "start" else "error")
        assert driver.last_error in reply["error"] and "重启驱动" in reply["error"]


def test_long_motion_does_not_add_another_mcp_timeout(monkeypatch):
    driver = enabled_driver()
    clock = Mock()
    clock.monotonic.side_effect = [0, head.MAX_SEQUENCE_SECONDS]
    monkeypatch.setattr(head, "time", clock)
    monkeypatch.setattr(driver, "execute", AsyncMock())
    action_id = "head_gesture_test"
    monkeypatch.setattr(driver._response_sent, "wait", Mock(return_value=True))
    driver.run_action(action_id, [], 25, {}, threading.Event(), AsyncMock(), action="reset")
    driver._response_sent.wait.assert_called_once_with(timeout=0)
    schema = driver.get_tool()["inputSchema"]
    assert head.MAX_SEQUENCE_SECONDS == 52
    assert head.HALT_CONFIRM_S == 4
    assert head.CLEANUP_RESERVE_S == 40  # halt, confirmation, release/status, socket close, ACP
    assert schema["x-completion"]["timeout"] == head.MAX_SEQUENCE_SECONDS + head.CLEANUP_RESERVE_S


def test_shutdown_starts_cancellation_before_join_and_blocks_new_actions():
    driver = enabled_driver()
    driver.cancelled = threading.Event()
    driver.worker = Mock(spec=threading.Thread)
    driver.begin_shutdown()
    assert driver.cancelled.is_set()
    driver.worker.join.assert_not_called()
    driver.worker = driver.cancelled = None  # the worker has finished
    assert "关闭" in driver.dispatch("nod", {"confirm_motion": True})["error"]


def test_shutdown_during_connect_does_not_acquire_control(monkeypatch, timed_session):
    driver = enabled_driver()
    driver.cancelled = threading.Event()
    client = head.aiohttp.ClientSession()

    async def connect(url):
        driver.begin_shutdown()
        return client.ws_connect.return_value

    client.ws_connect.side_effect = connect
    with pytest.raises(head.HeadMotionCancelled):
        asyncio.run(driver.execute([((0, 10), 0)], 25, driver.cancelled))
    timed_session.acquire_control.assert_not_awaited()


def test_shutdown_cancels_and_joins_head_worker():
    driver = enabled_driver()
    driver.stop()  # idle
    driver.cancelled = threading.Event()
    worker = driver.worker = threading.Thread(target=driver.cancelled.wait, daemon=True)
    worker.start()
    try:
        driver.stop()
        assert driver.cancelled.is_set()
        assert not worker.is_alive()
    finally:
        driver.cancelled.set()
        worker.join(timeout=1)


def test_shutdown_join_uses_remaining_time_after_other_cards_stop(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 10
    monkeypatch.setattr(head, "time", clock)
    driver = enabled_driver()
    worker = driver.worker = Mock(spec=threading.Thread)
    worker.is_alive.return_value = False
    driver.begin_shutdown()
    clock.monotonic.return_value += 8
    driver.stop()
    worker.join.assert_called_once_with(timeout=head.SHUTDOWN_WAIT_S - 8)


def test_head_join_and_other_actuator_shutdown_do_not_wait_for_each_other(monkeypatch):
    # Importing the driver entry point must not replace pytest's capture streams.
    monkeypatch.setattr("common.logsafe.install", lambda: None)
    from rokae.helios.main import stop_plugins

    driver = enabled_driver()
    driver.cancelled = threading.Event()
    worker = driver.worker = Mock(spec=threading.Thread)
    worker.is_alive.return_value = False
    joining = threading.Event()
    stopped = threading.Event()
    observations = []

    def join(timeout):
        joining.set()
        observations.append(stopped.wait(2))

    def stop_other():
        observations.append(driver.cancelled.is_set() and joining.wait(2))
        stopped.set()

    worker.join.side_effect = join
    other = Mock()
    other.stop.side_effect = stop_other
    stop_plugins(DriverBundle([driver, other]), driver)
    assert observations == [True, True]
    worker.join.assert_called_once()
    other.stop.assert_called_once()


def test_shutdown_reports_stuck_head_worker_and_continues_cleanup(capsys):
    driver = enabled_driver()
    driver.cancelled = threading.Event()
    worker = driver.worker = Mock(spec=threading.Thread)
    worker.is_alive.return_value = True
    other = Mock()

    DriverBundle([other, driver]).stop_all()

    assert driver.cancelled.is_set()
    timeout = worker.join.call_args.kwargs["timeout"]
    service = Path(head.__file__).parent / "deploy" / "service.yml"
    grace = yaml.safe_load(service.read_text(encoding="utf-8"))["rokae-helios"]["stop_grace_period"]
    assert head.CLEANUP_RESERVE_S <= timeout < int(grace.removesuffix("s"))
    assert driver.worker is worker
    output = capsys.readouterr().out
    assert "HeliosHead stop failed" in output and "iNex HMI" in output
    other.stop.assert_called_once_with()


def test_head_and_teaching_share_motion_gate(monkeypatch, configured_core):
    gate = threading.Lock()
    driver = enabled_driver(motion_gate=gate)
    execute = AsyncMock()
    monkeypatch.setattr(driver, "execute", execute)
    complete = capture_completion(monkeypatch)
    with gate:
        assert "示教" in driver.dispatch("reset", {"confirm_motion": True})["error"]
        execute.assert_not_called()
    with monkeypatch.context() as failed:
        failed.setattr(threading.Thread, "start", Mock(side_effect=RuntimeError))
        assert "error" in driver.dispatch("reset", {"confirm_motion": True})
        assert not gate.locked()
    result = driver.dispatch("reset", {"confirm_motion": True})
    driver.response_sent(result["action_id"])
    assert complete()[1] == "completed"
    assert not gate.locked()
