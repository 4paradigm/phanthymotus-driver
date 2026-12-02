import asyncio
import math
import ssl
import struct
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios import head, inex_sdk
from rokae.helios.head import HeliosHead, InexHeadSession
from rokae.helios.inex_sdk import InexSdk


SDK_STATES = SimpleNamespace(MOTION_PROFILE_JOINT_POSITION=1, STATE_IDLE=0, STATE_READY=1,
                             STATE_RUNNING=2)


@pytest.mark.parametrize(
    ("action", "waypoints"),
    [
        ("nod", [((0, 12), 0), ((0, 0), 0)] * 2),
        ("shake", [((-25, 0), 0), ((25, 0), 0)] * 2 + [((0, 0), 0)]),
        ("scan", [((25, 0), 1.0), ((0, 0), 0), ((-25, 0), 1.0), ((0, 0), 0)] * 2),
        ("reset", [((0, 0), 0)]),
    ],
)
def test_head_gesture_defaults(monkeypatch, action, waypoints):
    driver = HeliosHead({"head_control_url": "ws://inex.invalid/ws"})
    execute = AsyncMock()
    monkeypatch.setattr(driver, "execute", execute)
    complete = capture_completion(monkeypatch)
    bundle = DriverBundle([driver])

    result = bundle.dispatch("head_gesture", {"action": action, "confirm_motion": True})

    targets = [pose for pose, _ in waypoints]
    assert result == {"state": "running", "action_id": result["action_id"],
                      "targets_deg": targets, "speed_deg_s": 25}
    action_id, status, receipt = complete()
    assert (action_id, status) == (result["action_id"], "completed")
    assert receipt == {"state": "completed", "targets_deg": targets, "speed_deg_s": 25}
    execute.assert_awaited_once()
    assert execute.await_args.args[:2] == (waypoints, 25)


def test_head_gesture_schema_requires_confirmation_only_for_motion():
    schema = HeliosHead({}).get_tool()["inputSchema"]
    motion_actions = ["nod", "shake", "scan", "reset"]
    assert schema["x-is-dangerous"] is True
    confirmation = schema["properties"]["confirm_motion"]
    assert confirmation["type"] == "boolean" and confirmation["const"] is True
    assert schema["required"] == ["action"]
    assert schema["allOf"] == [{
        "if": {"properties": {"action": {"enum": motion_actions}}},
        "then": {"required": ["confirm_motion"]},
    }]
    for action in motion_actions:
        action_schema = schema["x-action-params"][action]
        assert "confirm_motion" in action_schema["params"]
        assert action_schema["required"] == ["confirm_motion"]
    assert schema["x-action-params"]["cancel"]["params"] == []


@pytest.mark.parametrize(("action", "parameter", "value", "accepted"), [
    ("nod", "nod_amplitude", 40, True),
    ("nod", "nod_amplitude", 40.1, False),
    ("nod", "nod_amplitude", 0.5, False),
    ("shake", "shake_amplitude", 90, True),
    ("shake", "shake_amplitude", 90.1, False),
    ("scan", "scan_amplitude", 90, True),
    ("scan", "scan_amplitude", 90.1, False),
    ("reset", "speed", 0.25, True),
    ("reset", "speed", 0.2, False),
    ("reset", "speed", 25, True),
    ("reset", "speed", 30, False),
    ("reset", "speed", None, False),
])
def test_head_gesture_accepts_only_in_range_parameters(monkeypatch, action, parameter, value, accepted):
    driver = HeliosHead({"head_control_url": "ws://inex.invalid/ws"})
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    result = driver.dispatch(action, {"confirm_motion": True, parameter: value})

    assert worker.called is accepted
    if accepted:
        assert result["state"] == "running"
    else:
        assert parameter in result["error"]


@pytest.mark.parametrize("action", ["nod", "shake", "scan", "reset"])
@pytest.mark.parametrize("args", [{}, {"confirm_motion": False},
                                  {"confirm_motion": "true"}, {"confirm_motion": 1}])
def test_head_gesture_rejects_unconfirmed_motion_before_creating_worker(monkeypatch, action, args):
    bundle = DriverBundle([HeliosHead({"head_control_url": "ws://inex.invalid/ws"})])
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    result = bundle.dispatch("head_gesture", {"action": action, **args})

    assert "confirm_motion=true" in result["error"]
    assert "action_id" not in result
    worker.assert_not_called()


def test_head_gesture_local_control_requires_saved_opt_in(monkeypatch):
    monkeypatch.delenv("HELIOS_HEAD_CONTROL_URL", raising=False)
    driver = HeliosHead({})
    bundle = DriverBundle([driver])
    worker = Mock()
    monkeypatch.setattr(head.threading, "Thread", worker)

    def call(action, **args):
        return bundle.dispatch("head_gesture", {"action": action, **args})

    assert call("start", head_control="enabled") == {
        "state": "ready", "motion_enabled": False,
    }
    assert "error" in call("config", head_control=True)
    assert "启用 iNex" in call("nod", confirm_motion=True)["error"]
    worker.assert_not_called()
    assert call("config", head_control="enabled") == {
        "state": "configured", "motion_enabled": True,
    }
    assert "confirm_motion=true" in call("nod")["error"]
    assert call("nod", confirm_motion=True)["state"] == "running"
    worker.return_value.start.assert_called_once()

    assert call("config", head_control="disabled") == {
        "state": "configured", "motion_enabled": False,
    }
    assert driver.cancelled.is_set()
    assert "启用 iNex" in call("nod", confirm_motion=True)["error"]
    assert call("cancel") == {"state": "cancel_requested"}
    assert call("stop") == {"state": "idle"}


def test_head_gesture_never_acquires_control_from_another_operator(monkeypatch):
    session = InexHeadSession(None, threading.Event(), None)
    rpc = AsyncMock(return_value={"held": True, "owner_name": "operator"})
    monkeypatch.setattr(session, "rpc", rpc)

    with pytest.raises(RuntimeError, match="operator"):
        asyncio.run(session.acquire_control())

    rpc.assert_awaited_once_with("session/status", {}, timeout=2)


def capture_completion(monkeypatch):
    complete = threading.Event()
    sent = []

    async def record(*args):
        sent.append(args)
        complete.set()

    def receipt():
        assert complete.wait(2), "driver did not report completion"
        assert len(sent) == 1
        return sent[0]

    monkeypatch.setattr(head, "notify_completion", record)
    return receipt


@pytest.mark.parametrize(("version", "message"), [
    (None, "未检测到已挂载"),
    ("version=1.0.2\n", "版本不匹配"),
    ("version=1.0.3\n", "不完整或无法加载"),
])
def test_unavailable_host_sdk_reports_error_without_contacting_controller(
        monkeypatch, tmp_path, version, message):
    monkeypatch.setattr(inex_sdk, "SDK_DIR", tmp_path)
    if version is not None:
        (tmp_path / "VERSION").write_text(version, encoding="utf-8")
    load_library = Mock(side_effect=OSError("missing library"))
    monkeypatch.setattr(inex_sdk.ctypes, "CDLL", load_library)
    controller = Mock()
    monkeypatch.setattr(head.aiohttp, "ClientSession", controller)
    complete = capture_completion(monkeypatch)
    driver = HeliosHead({"head_control_url": "ws://127.0.0.1:8888/ws"})

    driver.start()
    result = driver.dispatch("nod", {"confirm_motion": True})

    action_id, status, receipt = complete()
    assert (action_id, status) == (result["action_id"], "error")
    assert message in receipt["error"]
    assert load_library.called is (version == "version=1.0.3\n")
    controller.assert_not_called()


def feedback():
    return {
        "joint/state": {"pos": {key: [0.0] * count for key, (_, count) in head.GROUPS.items()}},
        "robot/system_status": {"powered_mask": 8, "profile": 1, "state": 1},
        "safety/estop_status": {"estop_active": False},
        "plan/status": {"global_active": 0, **{
            group: {"planner_state": 0} for group in ("body", "left_arm", "right_arm")
        }},
    }


@pytest.mark.parametrize("condition, message", [
    ("missing", "Missing or stale"),
    ("stale", "Missing or stale"),
    ("estop", "Emergency stop"),
    ("unpowered", "not powered"),
    ("busy", "planner is busy"),
])
def test_head_rejects_unsafe_feedback_before_sending_motion(condition, message, monkeypatch):
    session = InexHeadSession(None, threading.Event(), SimpleNamespace(wire=SDK_STATES))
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
    else:
        session.state["plan/status"][1]["global_active"] = 1

    with pytest.raises(RuntimeError, match=message):
        asyncio.run(session.move([0, 5], 0.4))
    rpc.assert_not_awaited()


@pytest.mark.parametrize("condition", ["unpowered", "already_powered", "estop", "wrong_profile", "lost_lease"])
def test_head_power_is_requested_only_after_control_and_initial_checks(monkeypatch, condition):
    sdk = AsyncMock()
    sdk.wire = SDK_STATES
    session = InexHeadSession(None, threading.Event(), sdk)
    initial = feedback()
    initial["robot/system_status"]["powered_mask"] = 8 if condition == "already_powered" else 0
    if condition == "wrong_profile":
        initial["robot/system_status"]["profile"] = 2
    if condition == "estop":
        initial["safety/estop_status"]["estop_active"] = True
    session.state = {key: (time.monotonic(), item) for key, item in initial.items()}

    async def rpc(method, args):
        if method == "session/status":
            return {"mine": condition != "lost_lease"}
        assert method == "session/heartbeat" and args == {"hold": False}
        return {}

    async def power_on(_):
        session.state["robot/system_status"] = (time.monotonic(), {
            "powered_mask": 8, "profile": 1, "state": 1,
        })

    monkeypatch.setattr(session, "rpc", AsyncMock(side_effect=rpc))
    sdk.power_on_head.side_effect = power_on
    if condition in ("estop", "wrong_profile", "lost_lease"):
        with pytest.raises(RuntimeError):
            asyncio.run(session.ensure_head_power())
    else:
        asyncio.run(session.ensure_head_power())
        assert session.head_powered()
    assert sdk.power_on_head.await_count == (1 if condition == "unpowered" else 0)


def test_sdk_uses_only_the_head_power_group_and_motion_partition():
    sdk = InexSdk()
    sdk.wire = SimpleNamespace(PART_HEAD=3, SERVO_GROUP_EXTERNAL=4, FMT_QUERY="<I",
                               FMT_GET_SOFT_REP="<III4x14di4x", FMT_CODE_REQ="<ii",
                               FMT_CODE_REP="<i", FMT_MOVETOJOINT="<II27d",
                               FMT_MOTION_REP="<IIIII", FMT_HALT="<II")
    sdk.client = Mock()
    sdk.client.call_rpc_async.return_value = 7
    sdk.client.publish.return_value = 0
    keep_control = AsyncMock()
    positions = {"body": [1, 2, 3, 4], "head": [5, 6],
                 "left_arm": [0] * 7, "right_arm": [0] * 7}
    limits = struct.pack(sdk.wire.FMT_GET_SOFT_REP, 0, 0, 2, -180, -30, *([0] * 5),
                         90, 40, *([0] * 5), 0)
    token = bytes(range(16))
    sdk.client.poll_rpc.side_effect = [
        (0, limits),
        (0, struct.pack("<i", 0)),
        (4, b""),
        (0, struct.pack("<IIIII4x16s", 0, 1, 0, 0, 0, token)),
        (0, struct.pack("<IIIIII", 0, 0, 0, 0, 0, 0)),
    ]

    async def exercise():
        assert await sdk.head_limits() == ((-180, -30), (90, 40))
        await sdk.power_on_head(keep_control)
        assert await sdk.move_head(positions, 0.4, keep_control) == token
        sdk.motion_heartbeat(token, 1)
        sdk.motion_heartbeat(token, 2)
        await sdk.halt_head()

    asyncio.run(exercise())
    limits_req, power_req, move_req, halt_req = [c.args for c in sdk.client.call_rpc_async.call_args_list]
    assert limits_req == ("robot/get_soft_limits", struct.pack("<I", 3))
    assert power_req == ("robot/power_on", struct.pack("<ii", 0, 4))
    assert move_req[0] == "robot/start_movetojoint"
    move = struct.unpack("<II27d", move_req[1])
    assert move[:14] == (3, 0, 1, 2, 3, 4, 0, 0, 5, 6, 0, 0, 0, 0)
    assert move[-1] == 0.4
    assert halt_req == ("robot/halt", struct.pack("<II", 3, 0))
    assert [c.args for c in sdk.client.publish.call_args_list] == [
        ("robot/single_point_heartbeat", struct.pack("<16sQ", token, sequence))
        for sequence in (1, 2)
    ]
    keep_control.assert_awaited_once()


def test_sdk_rejects_a_truncated_motion_reply():
    sdk = InexSdk()
    sdk.wire = SimpleNamespace(PART_HEAD=3, FMT_HALT="<II", FMT_MOTION_REP="<IIIII")
    sdk.client = Mock()
    sdk.client.call_rpc_async.return_value = 7
    sdk.client.poll_rpc.return_value = (0, b"\0" * 12)

    with pytest.raises(RuntimeError, match="实际 12，至少 20 字节"):
        asyncio.run(sdk.halt_head())


@pytest.mark.parametrize("scenario", [
    None, "stop", "on_interrupt_motion", "on_interrupt_all", "narrow_limits", "invalid_limits",
    "heartbeat_failed",
])
@pytest.mark.parametrize("final_heartbeat_error", [None, "timeout", "rpc_error"])
def test_head_socket_execution_reports_terminal_state_and_releases(
    monkeypatch, scenario, final_heartbeat_error,
):
    monkeypatch.delenv("HELIOS_HEAD_CONTROL_URL", raising=False)
    driver = HeliosHead({})
    assert driver.dispatch("config", {"head_control": "enabled"})["motion_enabled"] is True
    complete = capture_completion(monkeypatch)
    motions = []
    sent = []
    readings = feedback()
    limit_error = scenario in ("narrow_limits", "invalid_limits")

    class Socket:
        def __init__(self):
            self.pending = []
            self.owned = False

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
                result = {"held": self.owned, "mine": self.owned}
            elif method == "session/acquire":
                assert params["force"] is False
                self.owned = True
                result = {"mine": True}
            elif method == "session/heartbeat" and params == {"hold": False}:
                if final_heartbeat_error == "timeout":
                    self.pending.append(asyncio.TimeoutError())
                    return
                if final_heartbeat_error == "rpc_error":
                    self.pending.append({"id": message["id"], "error": {"code": -32000}})
                    return
            self.pending.append({"id": message["id"], "result": result})

        async def receive_json(self, timeout):
            response = self.pending.pop(0)
            if isinstance(response, Exception):
                raise response
            return response

    socket = Socket()
    sdk = AsyncMock()
    sdk.__aenter__.return_value = sdk
    sdk.wire = SDK_STATES
    sdk.spin_once = Mock()
    def motion_heartbeat(*_):
        if scenario == "heartbeat_failed":
            raise RuntimeError("SDK heartbeat failed")
        reading = readings["joint/state"]
        reading["pos"]["head"] = list(map(math.radians, motions[-1]))
        socket.pending.append({"method": "joint/state", "params": reading})

    sdk.motion_heartbeat = Mock(side_effect=motion_heartbeat)
    if scenario == "invalid_limits":
        sdk.head_limits.side_effect = RuntimeError("invalid SDK soft limits")
    else:
        pitch_max = 10 if scenario == "narrow_limits" else 40
        sdk.head_limits.return_value = ((-180, -30), (90, pitch_max))

    async def move(positions, speed, _):
        assert socket.owned and speed == 1
        motions.append(positions["head"])
        if scenario == "stop":
            assert driver.dispatch("stop", {}) == {"state": "idle"}
        elif scenario in ("on_interrupt_motion", "on_interrupt_all"):
            binding = driver.get_tool()["inputSchema"]["x-hooks"][scenario]
            assert driver.dispatch(binding["action"], {}) == {"state": "cancel_requested"}
        return bytes([len(motions)]) * 16

    sdk.move_head.side_effect = move
    monkeypatch.setattr(head, "InexSdk", Mock(return_value=sdk))

    class Client:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return None

        async def ws_connect(self, url):
            assert url == "ws://127.0.0.1:8888/ws"
            return socket

    monkeypatch.setattr(head.aiohttp, "ClientSession", Client)
    result = driver.dispatch("nod", {"cycles": 1, "confirm_motion": True})
    action_id, status, receipt = complete()
    assert result["state"] == "running"
    assert action_id == result["action_id"]
    assert status == receipt["state"]
    if limit_error:
        assert status == "error"
        assert not motions
        sdk.halt_head.assert_not_awaited()
    elif scenario == "heartbeat_failed":
        assert status == "error" and receipt["error"] == "SDK heartbeat failed"
        assert motions == [[0, 12]]
        sdk.halt_head.assert_awaited_once()
    elif scenario:
        assert status == "cancelled"
        assert motions == [[0, 12]]
        sdk.halt_head.assert_awaited_once()
        sdk.motion_heartbeat.assert_not_called()
    else:
        assert status == "completed"
        assert motions == [[0, 12], [0, 0]]
        sdk.halt_head.assert_not_awaited()
        assert [c.args for c in sdk.motion_heartbeat.call_args_list] == [(b"\1" * 16, 1), (b"\2" * 16, 1)]
    sdk.head_limits.assert_awaited_once()
    sdk.power_on_head.assert_not_awaited()
    assert "robot/start_movetojoint" not in sent
    assert sent[-2:] == ["session/heartbeat", "session/release"]


def test_shake_five_cycles_contains_five_left_right_pairs_and_returns_to_center():
    poses = HeliosHead.build_waypoints("shake", {"shake_amplitude": 25, "cycles": 5})
    assert poses == [((-25, 0), 0), ((25, 0), 0)] * 5 + [((0, 0), 0)]


@pytest.mark.parametrize("host,ca_file,tls_mode,check_hostname", [
    ("127.0.0.1", None, ssl.CERT_NONE, False),
    ("localhost", "core-ca.pem", ssl.CERT_REQUIRED, False),
    ("core.example", None, ssl.CERT_REQUIRED, True),
    ("core.example", "core-ca.pem", ssl.CERT_REQUIRED, True),
])
def test_completion_retries_until_core_acknowledges_the_same_action(
    monkeypatch, host, ca_file, tls_mode, check_hostname,
):
    monkeypatch.setenv("AGENT_CORE_URL", f"https://{host}:15678/")
    if ca_file:
        monkeypatch.setenv("AGENT_CORE_CA_CERT", ca_file)
    else:
        monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    context = ssl.create_default_context()
    contexts = []

    def make_context(cafile):
        contexts.append(cafile)
        return context

    monkeypatch.setattr(head.ssl, "create_default_context", make_context)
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
    asyncio.run(head.notify_completion("head_gesture_test", "error", {"error": "Head is not powered"}))

    assert len(captured) == 3
    assert contexts == [ca_file]
    expected = {
        "action_id": "head_gesture_test", "status": "error",
        "result": {"error": "Head is not powered"}, "tool": "head_gesture",
    }
    for url, options in captured:
        assert url == f"https://{host}:15678/api/acp/complete"
        assert options["ssl"].verify_mode == tls_mode
        assert options["ssl"].check_hostname is check_hostname
        assert options["allow_redirects"] is False
        assert {key: value for key, value in options["json"].items() if key != "ts"} == expected


def test_missing_completion_acknowledgement_blocks_next_motion(monkeypatch, capsys):
    driver = HeliosHead({"head_control_url": "ws://inex.invalid/ws"})
    execute = AsyncMock()
    notify = AsyncMock(side_effect=RuntimeError("Agent Core did not acknowledge the action ID"))
    monkeypatch.setattr(driver, "execute", execute)
    monkeypatch.setattr(head, "notify_completion", notify)
    cancelled = threading.Event()
    driver.run_action("head_gesture_test", [], 25, {}, cancelled)
    notify.assert_awaited_once_with("head_gesture_test", "completed", {"state": "completed"})
    log = capsys.readouterr().out
    assert "failed for head_gesture_test" in log and "did not acknowledge" in log

    assert "回执未获 Core 确认" in driver.dispatch("nod", {"confirm_motion": True})["error"]
    assert driver.dispatch("stop", {}) == {"state": "idle"}
    execute.assert_awaited_once()
