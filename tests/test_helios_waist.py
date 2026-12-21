import asyncio
import json
import math
from pathlib import Path
import struct
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest
import yaml

from rokae.helios_waist import card, controller, rpc, worker


@pytest.fixture
def waist(monkeypatch):
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(1.0, 2.0, 3.0, 4.0),
    )
    backend.soft_limits.return_value = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))
    backend.move.return_value = {"state": "completed", "max_error_deg": 0.1}
    backend.power.side_effect = lambda on: SimpleNamespace(
        powered=on, angles_deg=(1.0, 2.0, 3.0, 4.0),
    )
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    return card.WaistCard({"state_url": "ws://localhost:8888/ws",
                           "async_actions": False}), backend


def test_unknown_action_returns_none_for_runtime_unsupported_path(waist):
    plugin, backend = waist
    assert plugin.dispatch("not_a_waist_action", {}) is None
    backend.acquire.assert_not_called()


@pytest.mark.parametrize("action", ["move_waist_absolute", "move_waist_relative", "power_on", "power_off"])
@pytest.mark.parametrize("confirm", [None, False, 1, "true"])
def test_confirmation_rejects_without_opening_controller(waist, action, confirm):
    plugin, backend = waist
    with pytest.raises(ValueError, match="confirm_move=true"):
        plugin.dispatch(action, {"j4": 3, "confirm_move": confirm})
    backend.acquire.assert_not_called()


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf"), True, "3"])
def test_invalid_axis_never_acquires_control(waist, value):
    plugin, backend = waist
    with pytest.raises(ValueError, match="finite"):
        plugin.dispatch("move_waist_absolute", {"j4": value, "confirm_move": True})
    backend.acquire.assert_not_called()


@pytest.mark.parametrize("speed", [0, 4, 11, True, 5.0])
def test_invalid_speed_never_acquires_control(waist, speed):
    plugin, backend = waist
    with pytest.raises(ValueError, match="speed"):
        plugin.dispatch("move_waist_relative", {"j4": 3, "speed": speed, "confirm_move": True})
    backend.acquire.assert_not_called()


@pytest.mark.parametrize("action,args,message", [
    ("move_waist_absolute", {}, "at least one"),
    ("move_waist_absolute", {"j1": 6}, "outside soft limits"),
    ("move_waist_relative", {"j1": 5}, "outside soft limits"),
    ("move_waist_relative", {"j4": 21}, "single-request limit"),
])
def test_invalid_target_does_not_reach_motor_backend(waist, action, args, message):
    plugin, backend = waist
    with pytest.raises(ValueError, match=message):
        plugin.dispatch(action, {**args, "confirm_move": True})
    backend.move.assert_not_called()
    assert not plugin._active


def test_single_request_limit_allows_float_rounding(waist):
    plugin, backend = waist
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(1.0, 2.0, 3.0, 1.0))
    result = plugin.dispatch("move_waist_relative", {
        "j4": 20.0000000001, "speed": 5, "confirm_move": True,
    })
    assert result["state"] == "completed"
    backend.move.assert_called_once()


@pytest.mark.parametrize("action,j4,expected", [("move_waist_absolute", 7, 7), ("move_waist_relative", 3, 7)])
def test_success_keeps_omitted_axes_and_returns_plain_dict(waist, action, j4, expected):
    plugin, backend = waist
    result = plugin.dispatch(action, {"j4": j4, "confirm_move": True})
    target, speed, cancel = backend.move.call_args.args
    assert target == [1.0, 2.0, 3.0, expected]
    assert speed == 5 and not cancel.is_set()
    assert result["state"] == "completed"
    assert result["target_deg"] == target
    json.dumps(result, allow_nan=False)
    backend.release.assert_called_once()


@pytest.mark.parametrize("action", ["move_waist_absolute", "move_waist_relative", "power_on", "power_off"])
def test_active_action_is_rejected(waist, action):
    plugin, backend = waist
    plugin._active = True
    with pytest.raises(RuntimeError, match="active"):
        plugin.dispatch(action, {"j4": 3, "confirm_move": True})
    backend.acquire.assert_not_called()


def test_stop_lifecycle_cancels_and_returns_idle(waist):
    plugin, backend = waist
    plugin._active = True
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    assert plugin._cancel.is_set()
    plugin._active = False
    with pytest.raises(RuntimeError, match="stopped"):
        plugin.dispatch("move_waist_absolute", {"j4": 3, "confirm_move": True})
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    backend.acquire.assert_not_called()


def test_status_reports_stopped_and_active_lifecycle(waist):
    plugin, backend = waist
    backend.status.return_value = {"state": "ready", "powered": True}
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    stopped = plugin.dispatch("status", {})
    assert stopped["state"] == "stopped"
    assert stopped["accepting"] is False
    assert stopped["active_job"] is False
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    ready = plugin.dispatch("status", {})
    assert ready["state"] == "ready"
    assert ready["accepting"] is True
    assert ready["active_job"] is False


def test_interrupt_sets_running_motion_cancel_event(waist):
    plugin, backend = waist

    def move(target, speed, cancel):
        assert plugin.dispatch("request_stop", {}) == {"state": "stopping"}
        assert cancel.is_set()
        raise RuntimeError("motion cancelled")

    backend.move.side_effect = move
    with pytest.raises(RuntimeError, match="cancelled"):
        plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
    backend.release.assert_called_once()
    assert not plugin._active


@pytest.mark.parametrize("action,on", [("power_on", True), ("power_off", False)])
def test_power_reply_is_plain_dict_and_session_released(waist, action, on):
    plugin, backend = waist
    result = plugin.dispatch(action, {"confirm_move": True})
    assert result["state"] == "completed" and result["powered"] is on
    backend.power.assert_called_once_with(on)
    backend.release.assert_called_once()


@pytest.mark.parametrize("action,on", [("power_off", False), ("power_on", True)])
@pytest.mark.parametrize("extra", [{"preset_speed": None}, {"preset_speed": 5, "speed": 5}])
def test_power_ignores_motion_fields_but_requires_confirmation(waist, action, on, extra):
    plugin, backend = waist
    with pytest.raises(ValueError, match="confirm_move"):
        plugin.dispatch(action, extra)
    backend.power.assert_not_called()
    plugin.dispatch(action, dict(extra, confirm_move=True))
    backend.power.assert_called_once_with(on)
    backend.move.assert_not_called()


def test_benign_cleanup_timeout_does_not_fail_a_successful_action(waist):
    plugin, backend = waist
    backend.release.side_effect = RuntimeError(
        "iNex session release/cleanup failed: TimeoutError")
    backend.cleanup_benign = True
    result = plugin.dispatch("power_on", {"confirm_move": True})
    assert result["state"] == "completed"
    assert any("TimeoutError" in w for w in result.get("warnings", []))


def test_genuine_cleanup_failure_still_raises(waist):
    plugin, backend = waist
    backend.release.side_effect = RuntimeError("iNex resources remain open")
    backend.cleanup_benign = False
    with pytest.raises(RuntimeError, match="resources remain open"):
        plugin.dispatch("power_on", {"confirm_move": True})


def test_controller_passes_monitor_options_to_session(monkeypatch):
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend._call = MagicMock(return_value={"state": "completed"})
    cancel = threading.Event()
    backend.move([0, 0, 0, 3], 5, cancel)
    backend._call.assert_called_once_with(
        "move", (0, 0, 0, 3), 5, cancel, wait_timeout=80,
        timeout=60, start_timeout=4, tolerance=1.0,
    )


def test_sample_refreshes_feedback_and_converts_radians_to_degrees():
    async def run():
        session = controller.InexWaistSession()
        payloads = {
            controller.SYSTEM: {"state": 1, "robot_mode": 3, "powered_mask": 4},
            controller.PLAN: {"body": {"planner_state": 0}, "global_active": 0},
            controller.ESTOP: {"estop_active": 0},
            controller.JOINT: {"pos": {"waist": [0, 0, 0, math.pi / 2]},
                               "vel": {"waist": [0, 0, 0, math.pi / 180]}},
        }
        session.messages = {topic: (0, value) for topic, value in payloads.items()}
        pending = iter(payloads)

        async def receive(deadline):
            topic = next(pending)
            session.messages[topic] = (time.monotonic(), payloads[topic])

        session.receive = AsyncMock(side_effect=receive)
        result = await session.sample()
        assert session.receive.await_count == 4
        assert result.angles_deg[3] == pytest.approx(90)
        assert result.speeds_deg_s[3] == pytest.approx(1)
        assert result.received_at > 0

    asyncio.run(run())


def test_power_on_can_acquire_from_unpowered_idle(monkeypatch):
    async def run():
        session = controller.InexWaistSession()
        ws = SimpleNamespace(send_json=AsyncMock(), close=AsyncMock())
        client = SimpleNamespace(ws_connect=AsyncMock(return_value=ws))
        monkeypatch.setattr(controller.aiohttp, "ClientSession", lambda: client)
        session.sample = AsyncMock(return_value=SimpleNamespace(not_ready="unpowered"))
        session.rpc = AsyncMock(return_value={"mine": True})
        session.open_worker = AsyncMock()
        await session.open("ws://localhost/ws", acquire=True, sdk_root="/sdk", machine_id_file="/id")
        session.open_worker.assert_awaited_once()
        session.keepalive.cancel()
        await asyncio.gather(session.keepalive, return_exceptions=True)

    asyncio.run(run())


@pytest.mark.parametrize("unsafe", [
    {"estop": 1}, {"system_state": 2}, {"system_state": 3},
    {"robot_mode": 2},
    {"planner_state": 1}, {"global_active": 1}, {"speeds_deg_s": (0, 0, 1, 0)},
])
def test_power_on_rejects_busy_or_faulted_feedback(unsafe):
    async def run():
        session = controller.InexWaistSession()
        values = dict(estop=0, system_state=0, robot_mode=3, planner_state=0,
                      global_active=0, speeds_deg_s=(0, 0, 0, 0))
        session.sample = AsyncMock(return_value=SimpleNamespace(**{**values, **unsafe}))
        session._native_command = AsyncMock()
        with pytest.raises(controller.WaistNotReady):
            await session.power(True)
        session._native_command.assert_not_awaited()

    asyncio.run(run())


def test_power_on_allowed_from_unpowered_state_zero():
    async def run():
        session = controller.InexWaistSession()
        # Before the native command the controller reports state 0/unpowered;
        # after it, READY/powered. Power-on must be allowed to start from 0.
        counts = {"n": 0}

        def sample():
            counts["n"] += 1
            powered = counts["n"] > 1
            return SimpleNamespace(
                estop=0, system_state=1 if powered else 0, robot_mode=3,
                planner_state=0, global_active=0, speeds_deg_s=(0, 0, 0, 0),
                powered=powered)

        session.sample = AsyncMock(side_effect=sample)
        session._native_command = AsyncMock()
        session.renew_lease = AsyncMock()
        await session.power(True)
        session._native_command.assert_awaited_once()

    asyncio.run(run())


def test_power_off_requires_ready_state_one():
    async def run():
        session = controller.InexWaistSession()
        session.sample = AsyncMock(return_value=SimpleNamespace(
            estop=0, system_state=0, robot_mode=3, planner_state=0,
            global_active=0, speeds_deg_s=(0, 0, 0, 0), powered=True))
        session._native_command = AsyncMock()
        with pytest.raises(controller.WaistNotReady):
            await session.power(False)
        session._native_command.assert_not_awaited()

    asyncio.run(run())


def plan_bytes(part=0, state=1, elapsed=0.5):
    header = struct.pack("<QI4x", 7, 1)
    body = struct.pack("<6I2d", part, 1, state, 0, 2, 3, elapsed, 1.0)
    return header + body + bytes(3 * struct.calcsize("<6I2d"))


def test_decode_body_plan():
    result = rpc.decode_body_plan(plan_bytes())
    assert (result.sequence, result.planner_state, result.waypoint_total) == (7, 1, 3)


@pytest.mark.parametrize("payload", [b"", plan_bytes()[:-1], plan_bytes(part=1),
                                      plan_bytes(state=9), plan_bytes(elapsed=-1),
                                      plan_bytes(elapsed=float("nan"))])
def test_malformed_plan_is_rejected(payload):
    with pytest.raises(rpc.InexRpcError):
        rpc.decode_body_plan(payload)


def native_rpc(rc=0, raw=b""):
    client = SimpleNamespace(call_rpc=MagicMock(return_value=(rc, raw)))
    wire = SimpleNamespace(FMT_MOTION_REP="<IIIII", FMT_WP_LOAD_REP="<II",
                           FMT_PART="<I", FMT_HALT="<II", FMT_START_WP="<II",
                           FMT_CODE_REQ="<ii", FMT_CODE_REP="<i")
    return rpc.InexBodyRpc(client, wire)


@pytest.mark.parametrize("rc", [2, -2, True, "0"])
def test_native_transport_error_is_not_success(rc):
    with pytest.raises(rpc.InexRpcError, match="transport"):
        native_rpc(rc, struct.pack("<IIIII", 1, 1, 0, 0, 0)).start_waypoints()


@pytest.mark.parametrize("raw", [b"", b"short", struct.pack("<IIIII", 1, 1, 1, 0, 0),
                                  struct.pack("<IIIII", 1, 1, 0, 2, 0),
                                  struct.pack("<IIIII", 9, 1, 0, 0, 0),
                                  struct.pack("<IIIII", 1, 2, 0, 0, 0)])
def test_malformed_or_rejected_native_reply_fails(raw):
    with pytest.raises(rpc.InexRpcError):
        native_rpc(raw=raw).start_waypoints()


def test_mutating_native_command_renews_lease_but_stop_does_not():
    async def run():
        session = controller.InexWaistSession()
        session.native = object()
        writer = SimpleNamespace(write=lambda payload: None, drain=AsyncMock())
        session.native_writer = writer
        session.renew_lease = AsyncMock()
        session._native_reply = AsyncMock(return_value={"result": {"mode": 1}})

        await session._native_command("start")
        session.renew_lease.assert_awaited_once()
        session.renew_lease.reset_mock()
        await session._native_command("halt", require_lease=False)
        session.renew_lease.assert_not_awaited()

    asyncio.run(run())


def test_metadata_ports_match_and_lifecycle_schema(waist):
    root = Path(__file__).resolve().parents[1] / "rokae/helios_waist"
    config = yaml.safe_load((root / "config.yaml").read_text())
    metadata = yaml.safe_load((root / "driver.yaml").read_text())
    assert config["mcp_port"] == metadata["port"] == 15752
    assert metadata["mcp_url"] == "http://localhost:15752/mcp"
    assert waist[0].get_tool()["inputSchema"]["x-resource"] == ["arm", "waist", "leg"]


def test_waist_requires_ca_before_binding(monkeypatch):
    from rokae.helios_waist import main
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    with pytest.raises(RuntimeError, match="AGENT_CORE_CA_CERT"):
        main.main()


def test_bad_registration_config_does_not_raise(monkeypatch):
    from common import vendor_runtime
    thread = MagicMock()
    monkeypatch.setattr(vendor_runtime.threading, "Thread", thread)
    # Registration must never block the MCP endpoint: a bad URL / missing CA
    # is reported and skipped, not raised into main() before serve_forever().
    monkeypatch.setenv("AGENT_CORE_URL", "http://localhost:15678")
    assert vendor_runtime.start_registration(15752, {}, "rokae-helios-waist",
                                             ca_cert="/fake/ca.pem") is None
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    vendor_runtime.start_registration(15752, {}, "rokae-helios-waist", ca_cert="")
    vendor_runtime.start_registration(15752, {}, "rokae-helios-waist", ca_cert="/missing/ca.pem")
    thread.assert_not_called()


def test_registration_preserves_ca_verification(monkeypatch):
    import ssl
    from common import vendor_runtime
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    context = ssl.create_default_context()
    factory = MagicMock(return_value=context)
    monkeypatch.setattr(ssl, "create_default_context", factory)
    thread = MagicMock()
    monkeypatch.setattr(vendor_runtime.threading, "Thread", thread)
    vendor_runtime.start_registration(15752, {}, "waist", ca_cert="/test/ca.pem")
    factory.assert_called_once_with(cafile="/test/ca.pem")
    assert context.verify_mode == ssl.CERT_REQUIRED
    thread.return_value.start.assert_called_once()


def test_close_cancels_heartbeat_before_release():
    async def run():
        session = controller.InexWaistSession()
        session.owned = True
        session.socket = SimpleNamespace(close=AsyncMock())
        heartbeat_started = threading.Event()
        release_order = []

        async def heartbeat():
            heartbeat_started.set()
            await asyncio.sleep(10)

        async def rpc(method, params, *, lease=True, reply_timeout=3):
            assert method == "session/release"
            assert session.keepalive is None
            release_order.append(method)
            return {}

        session.keepalive = asyncio.create_task(heartbeat())
        await asyncio.to_thread(heartbeat_started.wait)
        session.rpc = rpc
        await session.close()
        assert release_order == ["session/release"]
        assert session.keepalive is None

    asyncio.run(run())


def test_body_waypoint_targets_land_in_body6_field():
    # The vendor SDK defines FMT_JOINT_WP_ENTRY as "body6 + head6 + arm7 + blend".
    # The waist drives the BODY group (part 0), so its j1..j4 must occupy the
    # first 6 doubles, NOT the arm7 segment used by the arm driver. Lock the
    # offsets so a future edit cannot silently command all-zero joints.
    wire = SimpleNamespace(FMT_JOINT_WP_ENTRY="<6d6d7dd", PLAN_MAX_WAYPOINTS=8)
    target = (-45.5, 91.0, -45.5, 12.0)
    data = worker._load_for_body(wire, target, 0.5)
    entry_size = struct.calcsize(wire.FMT_JOINT_WP_ENTRY)
    # data = part(4) + count(4) + entry*N + scale(8)
    first = data[8:8 + entry_size]
    fields = struct.unpack(wire.FMT_JOINT_WP_ENTRY, first)
    assert fields[0:4] == target          # body6 field holds j1..j4
    assert fields[4:6] == (0.0, 0.0)      # remaining body6 slots
    assert fields[6:12] == (0.0,) * 6     # head6 untouched
    assert fields[12:19] == (0.0,) * 7    # arm7 untouched (NOT the target)
    assert fields[19] == 0.0              # blend
    assert struct.unpack("<II", data[0:8]) == (worker.BODY_PART, 1)
    assert struct.unpack("<d", data[-8:])[0] == 0.5


def test_worker_socket_ipc_is_independent_of_sdk_stdout(tmp_path, monkeypatch, capfd):
    sdk = tmp_path / "sdk"
    sdk.mkdir()
    (sdk / "env.sh").write_text(f'export PYTHONPATH="{sdk}:$PYTHONPATH"\n')
    machine_id = tmp_path / "machine_id"
    machine_id.write_text("inex-test")
    (sdk / "robot_wire.py").write_text(
        'FMT_MOTION_REP="<IIIII"\nFMT_WP_LOAD_REP="<II"\nFMT_PART="<I"\n'
        'FMT_HALT="<II"\nFMT_START_WP="<II"\nFMT_CODE_REQ="<ii"\nFMT_CODE_REP="<i"\n'
    )
    (sdk / "inex.py").write_text(
        'import struct\nclass Client:\n'
        '    def connect(self, **kwargs):\n'
        '        print("SDK diagnostic on stdout", flush=True)\n'
        '        return 0\n'
        '    def spin_once(self): print("SDK request diagnostic", flush=True)\n'
        '    def call_rpc(self, service, request, timeout):\n'
        '        return 0, struct.pack("<IIIII", 1, 1, 0, 0, 0)\n'
        '    def disconnect(self): pass\n'
    )
    monkeypatch.setenv("PYTHONPATH", str(Path(__file__).resolve().parents[1]))

    async def run():
        session = controller.InexWaistSession()
        try:
            await session.open_worker("ws://localhost:8888/ws", str(sdk), str(machine_id))
            # The SDK writes to stdout unconditionally; the socketpair channel
            # must still deliver the native reply intact. No lease here (this
            # test only opens the worker), so skip the lease check.
            assert await session._native_command("start", require_lease=False) == {
                "mode": 1, "motion_active": 1}
        finally:
            await session.close()

    asyncio.run(run())
    stdout = capfd.readouterr().out
    assert "SDK diagnostic on stdout" in stdout
    assert "SDK request diagnostic" in stdout


def test_action_parameter_map_matches_declared_actions(waist):
    plugin, _ = waist
    tool = plugin.get_tool()
    schema = tool["inputSchema"]
    action_params = schema["x-action-params"]
    # ACTIONS, the schema's action enum and the per-action parameter map must
    # agree; this catches a hand-maintained list drifting from the schema.
    assert set(action_params) == set(card.ACTIONS)
    assert set(schema["properties"]["action"]["enum"]) == set(card.ACTIONS)
    for action in ("move_waist_absolute", "move_waist_relative", "power_on", "power_off"):
        assert "confirm_move" in action_params[action]["params"]
    for action in card.ACTIONS:
        assert set(action_params[action]["params"]) <= set(schema["properties"])


def test_soft_limits_can_use_the_read_only_rpc_path(waist):
    async def run():
        session = controller.InexWaistSession()
        session.rpc = AsyncMock(return_value={
            "n": 4, "q_min_deg": [-70, -90, -90, -180], "q_max_deg": [5, 140, 90, 90],
        })
        limits = await session.soft_limits(lease=False)
        session.rpc.assert_awaited_once_with(
            "robot/get_soft_limits", {"part": 0}, lease=False,
        )
        assert limits[0] == (-70.0, 5.0)
        await session.soft_limits()
        assert session.rpc.await_args.kwargs["lease"] is True

    asyncio.run(run())


def test_cancelled_move_never_loads_or_starts():
    async def run():
        session = controller.InexWaistSession()
        cancel = threading.Event()
        cancel.set()
        session.sample = AsyncMock()
        session.rpc = AsyncMock()
        session._native_command = AsyncMock()
        with pytest.raises(RuntimeError, match="cancelled"):
            await session.move([0, 0, 0, 3], 5, cancel,
                               timeout=10, start_timeout=2, tolerance=1.0)
        session.sample.assert_not_awaited()
        session.rpc.assert_not_awaited()
        session._native_command.assert_not_awaited()

    asyncio.run(run())


def test_cancel_after_load_clears_queue_without_start():
    async def run():
        session = controller.InexWaistSession()
        cancel = threading.Event()
        calls = []

        async def native(action, args=(), require_lease=True):
            calls.append(action)
            if action == "load":
                cancel.set()
            if action == "query":
                return {"global_active": 0, "waypoint_total": 0}
            return {}

        session.sample = AsyncMock(return_value=SimpleNamespace(not_ready=None))
        session.rpc = AsyncMock(return_value={})
        session._native_command = native
        with pytest.raises(RuntimeError, match="cancelled"):
            await session.move([0, 0, 0, 3], 5, cancel,
                               timeout=10, start_timeout=2, tolerance=1.0)
        assert calls == ["load", "cancel", "query"]

    asyncio.run(run())


def test_safe_stop_rejects_nonempty_queue():
    async def run():
        session = controller.InexWaistSession()
        session.native = object()
        session.sample = AsyncMock(return_value=SimpleNamespace(
            planner_state=0, global_active=0, speeds_deg_s=(0, 0, 0, 0)))
        replies = {
            "halt": {},
            "cancel": {},
            "query": {"global_active": 0, "planner_state": 0, "waypoint_total": 1},
        }

        async def native(action, args=(), require_lease=True):
            return replies[action]

        session._native_command = native
        with pytest.raises(RuntimeError, match="still active"):
            await session.safe_stop()

    asyncio.run(run())


def test_async_long_action_returns_id_and_reports_completion(monkeypatch):
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(powered=True, angles_deg=(1.0, 2.0, 3.0, 4.0))
    backend.soft_limits.return_value = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))
    backend.move.return_value = {"state": "completed", "max_error_deg": 0.1}
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    received = []
    done = threading.Event()
    plugin = card.WaistCard({"state_url": "ws://localhost/ws", "async_actions": True},
                            notify=lambda aid, status, result: (received.append((aid, status, result)), done.set()))
    try:
        plugin.start()
        reply = plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
        assert reply["state"] == "running" and reply["action_id"].startswith("rokae_waist_")
        assert done.wait(3)
        assert received[0][0] == reply["action_id"]
        assert received[0][1] == "completed"
    finally:
        plugin.stop()


@pytest.mark.parametrize("action,args", [("move_waist_relative", {"j4": 3}), ("power_on", {})])
def test_stop_before_worker_pickup_allows_restart(waist, action, args):
    plugin, backend = waist
    plugin.async_actions = True
    plugin._display_tried = True
    reports = []
    plugin.notify = lambda aid, status, result: reports.append((aid, status))
    plugin.start()
    pool = plugin._pool
    gate = threading.Event()
    # Occupy the only worker so stop deterministically sees a queued action.
    pool.submit(gate.wait, 5)
    try:
        first = plugin.dispatch(action, dict(args, confirm_move=True))
        plugin.stop()
    finally:
        gate.set()
        pool.shutdown(wait=True)
    assert reports == [(first["action_id"], "cancelled")]
    backend.acquire.assert_not_called()
    backend.power.assert_not_called()
    assert not plugin._active and plugin._job is None
    plugin.start()
    try:
        second = plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
        plugin._pool.shutdown(wait=True)
        assert reports[-1] == (second["action_id"], "completed")
        backend.move.assert_called_once()
    finally:
        plugin.stop()


def test_interrupt_hook_cancels_running_motion_and_releases_control(waist):
    plugin, backend = waist
    moving = threading.Event()
    reports = []

    def move(target, speed, cancel):
        moving.set()
        assert cancel.wait(3)
        raise controller.WaistMotionCancelled("motion cancelled")

    backend.move.side_effect = move
    plugin.async_actions = True
    plugin.notify = lambda aid, status, result: reports.append((aid, status))
    plugin._display_tried = True
    plugin.start()
    try:
        reply = plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
        assert moving.wait(2)
        hook = plugin.get_tool()["inputSchema"]["x-hooks"]["on_interrupt_motion"]
        assert plugin.dispatch(hook["action"], hook["params"]) == {"state": "stopping"}
        plugin._pool.shutdown(wait=True)
        assert reports == [(reply["action_id"], "cancelled")]
        backend.release.assert_called_once()
        assert not plugin._active
    finally:
        plugin.stop()


def test_async_completion_waits_for_response_hook(monkeypatch):
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(powered=True, angles_deg=(1.0, 2.0, 3.0, 4.0))
    backend.soft_limits.return_value = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))
    backend.move.return_value = {"state": "completed", "max_error_deg": 0.1}
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    plugin = card.WaistCard({"state_url": "ws://localhost/ws", "async_actions": True})
    delivered = []
    active_at_deliver = []
    finished = threading.Event()
    def deliver(aid, status, result):
        active_at_deliver.append(plugin._active)
        delivered.append((aid, status, result))
        finished.set()
    plugin._deliver = deliver
    try:
        plugin.start()
        reply = plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
        assert reply["state"] == "running"
        assert not finished.is_set()
        plugin.response_sent(str(reply["action_id"]))
        assert finished.wait(3)
        assert delivered[0][1] == "completed"
        # The card must stay busy until the completion is delivered, otherwise
        # a status poll can start the next action during this one's teardown.
        assert active_at_deliver[0] is True
    finally:
        plugin.stop()


def test_power_job_is_not_cancellable():
    plugin = card.WaistCard({"state_url": "ws://localhost/ws", "async_actions": True})
    cancellation = threading.Event()
    plugin._active = True
    plugin._job = {"action": "power_on", "cancel": cancellation,
                   "action_id": "rokae_waist_power_on_x", "response_sent": threading.Event()}
    reply = plugin.dispatch("request_stop", {})
    assert reply["state"] == "running"
    assert reply["reason"] == "power action is not cancellable"
    assert not cancellation.is_set()


def test_waist_card_declares_prefix(waist):
    plugin, _ = waist
    assert plugin.PREFIX == "waist"
    assert plugin.get_tool()["name"] == plugin.PREFIX


class _FakeAcpResponse:
    def __init__(self, body):
        self._body = json.dumps(body).encode()

    def read(self):
        return self._body

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


def _make_acp_plugin(monkeypatch, replies):
    monkeypatch.setenv("AGENT_CORE_CA_CERT", "/fake/ca.pem")
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    monkeypatch.setattr(card.ssl, "create_default_context", lambda cafile: SimpleNamespace())
    monkeypatch.setattr(card.time, "sleep", lambda _: None)
    calls = []

    def fake_urlopen(request, timeout, context):
        calls.append(json.loads(request.data))
        return _FakeAcpResponse(replies[len(calls) - 1])

    monkeypatch.setattr(card, "urlopen", fake_urlopen)
    plugin = card.WaistCard({"state_url": "ws://localhost/ws"})
    return plugin, calls


def test_missing_ca_logs_action_id_and_releases_busy_flag(waist, monkeypatch, capsys):
    plugin, _ = waist
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    plugin.async_actions = True
    reply = plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
    plugin.response_sent(reply["action_id"])
    plugin._pool.shutdown(wait=True)
    output = capsys.readouterr().out
    assert reply["action_id"] in output and "AGENT_CORE_CA_CERT" in output
    assert not plugin._active and plugin._job is None
    plugin.stop()


def test_acp_delivery_accepts_matching_acknowledgement(monkeypatch):
    plugin, calls = _make_acp_plugin(monkeypatch, [{"ok": True, "action_id": "aid-1"}])
    plugin._deliver("aid-1", "completed", {"state": "completed"})
    assert len(calls) == 1
    assert calls[0]["tool"] == plugin.PREFIX


def test_acp_delivery_retries_application_rejection_in_2xx(monkeypatch):
    plugin, calls = _make_acp_plugin(monkeypatch, [
        {"ok": False, "error": "unknown_pending"},
        {"ok": False, "error": "unknown_pending"},
        {"ok": False, "error": "unknown_pending"},
    ])
    with pytest.raises(RuntimeError, match="acknowledge"):
        plugin._deliver("aid-2", "completed", {})
    assert len(calls) == 3  # no early return on a 2xx application-level rejection


def test_acp_delivery_retries_mismatched_action_id(monkeypatch):
    plugin, calls = _make_acp_plugin(monkeypatch, [
        {"ok": True, "action_id": "other"},
        {"ok": True, "action_id": "aid-3"},
    ])
    plugin._deliver("aid-3", "completed", {})
    assert len(calls) == 2  # first ack does not match, second succeeds


def test_card_descriptions_are_english(waist):
    plugin, _ = waist
    tool = plugin.get_tool()
    texts = [tool["description"]]
    schema = tool["inputSchema"]
    texts += [p["description"] for p in schema["properties"].values()]
    texts += [a["description"] for a in schema["x-action-params"].values()
              if "description" in a]
    assert not any("\u4e00" <= ch <= "\u9fff" for t in texts for ch in t)


def test_joint_parameters_show_soft_limits(waist):
    plugin, _ = waist
    props = plugin.get_tool()["inputSchema"]["properties"]
    for index, field in enumerate(("j1", "j2", "j3", "j4")):
        low, high = plugin._display_limits[index]
        desc = props[field]["description"]
        assert "Soft limits" in desc
        assert f"{low:g}..{high:g} deg" in desc


def test_limit_note_states_source_honestly(waist):
    plugin, backend = waist
    # Robot offline at startup: probe fails, labels must not claim live values.
    backend.status.side_effect = RuntimeError("robot offline")
    offline = plugin.get_tool()["inputSchema"]["properties"]["j1"]["description"]
    assert "configured reference limits" in offline
    assert "controller values, not constants" not in offline
    # Robot online: a successful status probe makes the live claim truthful.
    backend.status.side_effect = None
    backend.status.return_value = {
        "limits_deg": [(-80, 10), (-95, 145), (-95, 95), (-185, 95)],
        "angles_deg": [1.0, 2.0, 3.0, 4.0],
    }
    plugin._display_tried = False
    plugin.dispatch("status", {})
    online = plugin.get_tool()["inputSchema"]["properties"]["j1"]["description"]
    assert "controller values, not constants" in online
    assert "configured reference limits" not in online


def test_absolute_motion_shows_current_angles(waist):
    plugin, backend = waist
    backend.status.return_value = {
        "angles_deg": [11.0, -22.0, 33.0, -44.0],
        "limits_deg": [(-80, 10), (-95, 145), (-95, 95), (-185, 95)],
    }
    plugin.dispatch("status", {})
    tool = plugin.get_tool()
    schema = tool["inputSchema"]
    move_desc = schema["x-action-params"]["move_waist_absolute"]["description"]
    assert "j1=11.0" in move_desc and "j4=-44.0" in move_desc
    assert "Current angles" in move_desc
    limits = [(-80, 10), (-95, 145), (-95, 95), (-185, 95)]
    for field, (low, high) in zip(("j1", "j2", "j3", "j4"), limits):
        assert f"{low:g}..{high:g} deg" in schema["properties"][field]["description"]


@pytest.mark.parametrize("height,expected", [
    (0, [-65.0, 130.0, -65.0, 4.0]),
    (50, [-32.5, 65.0, -32.5, 4.0]),
    (100, [0.0, 0.0, 0.0, 4.0]),
])
def test_set_leg_height_interpolates_three_motors(waist, height, expected):
    plugin, backend = waist
    result = plugin.dispatch("set_leg_height", {
        "height": height, "speed": 5, "confirm_move": True,
    })
    target, speed, cancel = backend.move.call_args.args
    assert target == pytest.approx(expected)
    assert speed == 5 and not cancel.is_set()
    assert result["state"] == "completed"
    assert result["target_deg"] == target


@pytest.mark.parametrize("height", [-1, 101, float("nan"), float("inf"), "50", True, None])
def test_set_leg_height_rejects_invalid_height(waist, height):
    plugin, backend = waist
    with pytest.raises(ValueError, match="height"):
        plugin.dispatch("set_leg_height", {
            "height": height, "speed": 5, "confirm_move": True,
        })
    backend.move.assert_not_called()
    backend.acquire.assert_not_called()


def test_set_leg_height_requires_confirmation(waist):
    plugin, backend = waist
    with pytest.raises(ValueError, match="confirm_move=true"):
        plugin.dispatch("set_leg_height", {"height": 50})
    backend.acquire.assert_not_called()


def test_home_waist_yaw_holds_other_axes(waist):
    plugin, backend = waist
    result = plugin.dispatch("home_waist_yaw", {"confirm_move": True})
    target, speed, cancel = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 0.0])
    assert speed == 5 and not cancel.is_set()
    assert result["state"] == "completed"


def test_home_leg_lift_holds_yaw(waist):
    plugin, backend = waist
    result = plugin.dispatch("home_leg_lift", {"confirm_move": True})
    target, speed, cancel = backend.move.call_args.args
    assert target == pytest.approx([-65.0, 130.0, -65.0, 4.0])
    assert speed == 5 and not cancel.is_set()
    assert result["state"] == "completed"


def test_leg_schema_exposes_new_actions_and_height(waist):
    plugin, _ = waist
    schema = plugin.get_tool()["inputSchema"]
    assert {"set_leg_height", "rotate_waist_absolute", "rotate_waist_relative", "home_waist_yaw", "home_leg_lift"} <= set(schema["x-action-params"])
    assert schema["properties"]["height"]["minimum"] == 0
    assert schema["properties"]["height"]["maximum"] == 100
    assert set(schema["x-completion"]["actions"]) >= {
        "set_leg_height", "rotate_waist_absolute", "rotate_waist_relative", "home_waist_yaw", "home_leg_lift",
    }


def test_speed_schema_matches_action_validation(waist):
    plugin, backend = waist
    schema = plugin.get_tool()["inputSchema"]
    for action in (*card.MOVES, *card.LEG_ACTIONS, *card.ROTATION_ACTIONS):
        key = "speed" if action in card.MOVES else "preset_speed"
        params = schema["x-action-params"][action]["params"]
        assert set(params) & {"speed", "preset_speed"} == {key}
        assert schema["properties"][key]["maximum"] == (10 if action in card.MOVES else 100)
    args = {"confirm_move": True, "preset_speed": 100}
    for action, extra in [("move_waist_relative", {"j4": 3}),
                          ("home_leg_lift", {"speed": 5}),
                          ("home_leg_lift", {"preset_speed": 101})]:
        with pytest.raises(ValueError, match="speed"):
            plugin.dispatch(action, {**args, **extra})
    backend.acquire.assert_not_called()
    plugin.dispatch("rotate_waist_relative", dict(args, angle=5))
    assert backend.move.call_args.args[1] == 100


def test_yaw_delta_limit_applies_inside_soft_limits(waist):
    plugin, backend = waist
    backend.feedback.return_value = SimpleNamespace(powered=True, angles_deg=(0, 0, 0, -150))
    with pytest.raises(ValueError, match="single-request limit"):
        plugin.dispatch("rotate_waist_absolute", {"angle": 60, "confirm_move": True})
    backend.move.assert_not_called()


def test_leg_preset_uses_explicit_larger_delta_cap(waist):
    plugin, backend = waist
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(-70.0, 140.0, -70.0, 0.0))
    assert plugin.preset_max_delta == 180.0
    result = plugin.dispatch("set_leg_height", {
        "height": 100, "speed": 5, "confirm_move": True,
    })
    assert result["state"] == "completed"
    target, _, _ = backend.move.call_args.args
    assert target == pytest.approx([0.0, 0.0, 0.0, 0.0])


def test_leg_preset_cap_can_be_configured(monkeypatch):
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(100.0, 100.0, 100.0, 0.0))
    backend.soft_limits.return_value = ((-180, 180), (-180, 180), (-180, 180), (-180, 180))
    backend.move.return_value = {"state": "completed", "max_error_deg": 0.1}
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    plugin = card.WaistCard({
        "state_url": "ws://localhost/ws", "async_actions": False,
        "preset_max_delta_deg": 10,
    })
    with pytest.raises(ValueError, match="single-request limit"):
        plugin.dispatch("set_leg_height", {
            "height": 100, "speed": 5, "confirm_move": True,
        })
    backend.move.assert_not_called()


def test_get_tool_does_not_probe_robot(waist):
    plugin, backend = waist
    backend.status.reset_mock()
    plugin.get_tool()
    backend.status.assert_not_called()


def test_rotate_waist_absolute_absolute_holds_other_axes(waist):
    plugin, backend = waist
    result = plugin.dispatch("rotate_waist_absolute", {
        "angle": 10, "speed": 100, "confirm_move": True,
    })
    target, speed, cancel = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 10.0])
    assert speed == 100 and not cancel.is_set()
    assert result["state"] == "completed"


def test_rotate_waist_relative_uses_current_yaw(waist):
    plugin, backend = waist
    result = plugin.dispatch("rotate_waist_relative", {
        "angle": 5, "speed": 100, "confirm_move": True,
    })
    target, speed, _ = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 9.0])
    assert speed == 100
    assert result["state"] == "completed"


@pytest.mark.parametrize("speed", [4, 101, True, 5.0])
def test_rotation_rejects_invalid_speed(waist, speed):
    plugin, backend = waist
    with pytest.raises(ValueError, match="speed"):
        plugin.dispatch("rotate_waist_absolute", {"angle": 10, "speed": speed, "confirm_move": True})
    backend.move.assert_not_called()


@pytest.mark.parametrize("angle", [float("nan"), float("inf"), "10", True])
def test_rotation_rejects_invalid_angle(waist, angle):
    plugin, backend = waist
    with pytest.raises(ValueError, match="angle"):
        plugin.dispatch("rotate_waist_absolute", {"angle": angle, "confirm_move": True})
    backend.move.assert_not_called()


def test_rotation_rejects_out_of_soft_limits(waist):
    plugin, backend = waist
    with pytest.raises(ValueError, match="outside soft limits"):
        plugin.dispatch("rotate_waist_absolute", {"angle": 100, "confirm_move": True})
    backend.move.assert_not_called()


def test_rotation_requires_confirmation(waist):
    plugin, backend = waist
    with pytest.raises(ValueError, match="confirm_move=true"):
        plugin.dispatch("rotate_waist_relative", {"angle": 1})
    backend.acquire.assert_not_called()


def test_completion_timeout_covers_bounded_waist_budget(waist):
    plugin, _ = waist
    schema = plugin.get_tool()["inputSchema"]
    required = 20 + 4 + 8 + (plugin.motion_timeout + 20) + 26 + 45 + 10 + 15.6
    assert schema["x-completion"]["timeout"] >= required
    assert schema["x-completion"]["timeout"] >= 230


def test_request_stop_is_documented_as_async_request(waist):
    plugin, backend = waist
    plugin._active = True
    plugin._job = {
        "action": "move_waist_absolute",
        "cancel": threading.Event(),
        "action_id": "rokae_waist_move_waist_absolute_x",
        "response_sent": threading.Event(),
    }
    result = plugin.dispatch("request_stop", {})
    assert result == {"state": "stopping"}
    description = plugin.get_tool()["inputSchema"]["x-action-params"]["request_stop"]["description"]
    assert "Request stop" in description
    assert "original action completion" in description


def test_all_async_actions_are_declared_for_completion(waist):
    plugin, _ = waist
    schema = plugin.get_tool()["inputSchema"]
    async_actions = set(card.MOVES) | set(card.LEG_ACTIONS) | set(card.ROTATION_ACTIONS) | set(card.POWER_ACTIONS)
    assert async_actions == set(schema["x-completion"]["actions"])
    assert async_actions <= set(card.ACTIONS)


def test_move_cleans_up_when_start_rpc_fails():
    async def run():
        session = controller.InexWaistSession()
        session.native = object()
        calls = []
        session.sample = AsyncMock(return_value=SimpleNamespace(
            not_ready=None, planner_state=0, global_active=0,
            speeds_deg_s=(0, 0, 0, 0), angles_deg=(0, 0, 0, 0)))
        session.rpc = AsyncMock(return_value={})

        async def native(action, args=(), require_lease=True):
            calls.append(action)
            if action == "start":
                raise TimeoutError("start reply lost")
            if action == "query":
                return {"global_active": 0, "waypoint_total": 0}
            return {}

        session._native_command = native
        with pytest.raises(TimeoutError, match="start reply lost"):
            await session.move([0, 0, 0, 3], 5, threading.Event(),
                               timeout=10, start_timeout=2, tolerance=1)
        assert calls[:2] == ["load", "start"]
        assert "halt" in calls and "cancel" in calls and "query" in calls

    asyncio.run(run())


def test_safe_stop_cancels_even_when_halt_fails():
    async def run():
        session = controller.InexWaistSession()
        session.native = object()
        calls = []
        session.sample = AsyncMock(return_value=SimpleNamespace(
            planner_state=0, global_active=0, speeds_deg_s=(0, 0, 0, 0)))

        async def native(action, args=(), require_lease=True):
            calls.append(action)
            if action == "halt":
                raise TimeoutError("halt reply lost")
            if action == "query":
                return {"global_active": 0, "waypoint_total": 0}
            return {}

        session._native_command = native
        with pytest.raises(RuntimeError, match="halt failed"):
            await session.safe_stop()
        assert calls == ["halt", "cancel", "query"]

    asyncio.run(run())


def test_safe_stop_rejects_no_standstill(monkeypatch):
    monkeypatch.setattr(controller, "SAFE_STOP_TIMEOUT_S", 0.01)

    async def run():
        session = controller.InexWaistSession()
        session.native = object()
        calls = []
        session.sample = AsyncMock(return_value=SimpleNamespace(
            planner_state=1, global_active=1, speeds_deg_s=(1, 1, 1, 1)))

        async def native(action, args=(), require_lease=True):
            calls.append(action)
            if action == "query":
                return {"global_active": 0, "waypoint_total": 0}
            return {}

        session._native_command = native
        with pytest.raises(RuntimeError, match="standstill"):
            await session.safe_stop()
        assert calls == ["halt", "cancel", "query"]

    asyncio.run(run())


def test_power_can_start_from_unpowered_ready_body():
    async def run():
        session = controller.InexWaistSession()
        samples = [
            SimpleNamespace(estop=0, system_state=1, robot_mode=3,
                            planner_state=0, global_active=0,
                            speeds_deg_s=(0, 0, 0, 0), powered=False),
            SimpleNamespace(estop=0, system_state=1, robot_mode=3,
                            planner_state=0, global_active=0,
                            speeds_deg_s=(0, 0, 0, 0), powered=True),
        ]
        session.sample = AsyncMock(side_effect=samples)
        session._native_command = AsyncMock(return_value={})
        session.renew_lease = AsyncMock()
        result = await session.power(True, timeout=1)
        assert result.powered is True
        session._native_command.assert_awaited_once()

    asyncio.run(run())
