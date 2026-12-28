"""Head protocol checks and isolation from the arm, waist and teaching clients."""

import asyncio
import threading
from unittest.mock import AsyncMock, Mock

import pytest

from rokae.helios import inex_sdk_rpc, inex_session, joint_controller
from rokae.helios.head import InexHeadSession
from rokae.helios.inex_session import InexRpcError, checked_result
from rokae.helios.joint_controller import JOINT, PLAN
from rokae.helios.teach_inex import TeachSession


def test_joint_and_socket_clients_share_protocol_definitions():
    assert joint_controller.TOPICS is inex_session.TOPICS
    assert InexRpcError is inex_sdk_rpc.InexRpcError


@pytest.mark.parametrize("side", ["head", "left", "right", "body"])
@pytest.mark.parametrize("heartbeat", [{"mine": True}, {"ok": True}, {"status": 0}])
@pytest.mark.parametrize("takeover", [False, True])
def test_renewal_and_release_match_the_same_socket_replies(side, heartbeat, takeover):
    # Use the actual RPC loops. A duplicate heartbeat acknowledgement must
    # never stand in for a status reply, even when it contains both flags.
    frames = [
        {"id": 1, "result": heartbeat},
        {"id": 1, "result": {"mine": True, "held": True}},
        {"id": 2, "result": {"mine": not takeover, "held": True}},
        {"method": "session/control", "params": {"mine": False}},
        {"id": 3, "result": {}},
        {"id": 4, "result": {"mine": False, "held": False}},
    ]
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(side_effect=frames), close=AsyncMock())
    if side == "head":
        client = InexHeadSession(socket, threading.Event())
    else:
        client = joint_controller.InexSession(side)
        client.socket = socket
        client.client = Mock(close=AsyncMock())
    client.owned = True

    async def exercise():
        if takeover:
            with pytest.raises(RuntimeError, match="控制权已转移|cannot verify iNex control lease"):
                await client.renew_lease()
        else:
            await client.renew_lease()
        assert client.owned is (not takeover)
        await client.close()

    asyncio.run(exercise())
    methods = ["session/heartbeat", "session/status"]
    if not takeover:
        methods += ["session/release", "session/status"]
    assert [c.args[0] for c in socket.send_json.await_args_list] == [
        {"jsonrpc": "2.0", "id": i, "method": method, "params": {}} for i, method in enumerate(methods, 1)
    ]
    assert not client.owned


@pytest.mark.parametrize("side", ["head", "left", "right", "body"])
@pytest.mark.parametrize("mine", [False, True, None, 0])
def test_release_needs_explicit_loss_on_the_original_connection(side, mine):
    if side == "head":
        client = InexHeadSession(None, threading.Event())
        release = client.release_lease
    else:
        client = joint_controller.InexSession(side)
        client.client = Mock(close=AsyncMock())
        release = client.close
    client.owned = True
    client.rpc = AsyncMock(side_effect=[{}, {} if mine is None else {"mine": mine}])
    if mine is False:
        asyncio.run(release())
    else:
        with pytest.raises(RuntimeError, match="cannot confirm"):
            asyncio.run(release())
    assert not client.owned
    assert [c.args[0] for c in client.rpc.await_args_list] == ["session/release", "session/status"]


@pytest.fixture
def session():
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock())
    client = InexHeadSession(socket, threading.Event())
    client.next_beat = float("inf")
    client.owned = True
    return client


@pytest.mark.parametrize("message", [None, {"method": JOINT, "params": []},
                                      {"method": PLAN, "params": {"head": False}}])
def test_malformed_feedback_never_replaces_state(session, message):
    session.socket.receive_json.return_value = message
    with pytest.raises(RuntimeError, match="invalid iNex"):
        asyncio.run(session.receive(1))
    assert not session.state


@pytest.mark.parametrize("result", [{}, {"status": False}, {"error_code": 1},
                                    {"status": 0, "reject_reason": 2}, {"status": 0, "ok": False}])
def test_motion_requires_explicit_success(session, result):
    session.socket.receive_json.return_value = {"id": 1, "result": result}
    with pytest.raises(InexRpcError, match="robot/halt"):
        asyncio.run(session.request_halt())
    assert not session.pending


@pytest.mark.parametrize("method, result, accepted", [
    ("robot/halt", {"status": 0.0}, False),
    ("robot/halt", {"status": 0, "ok": False}, False),
    ("robot/halt", {"status": 0, "ok": 1}, False),
    ("robot/halt", {"status": 0}, True),
    ("plan/cancel", {"error_code": 0}, True),
    ("plan/cancel", {"error_code": 0, "reject_reason": 1}, False),
    ("session/status", {"mine": True}, True),
    ("session/status", {"mine": True, "ok": False}, False),
    ("robot/power_on", {"code": 0}, True),
    ("robot/power_on", {"code": 0, "status": 0}, True),
    ("robot/power_on", {"status": 0}, False),
    ("robot/power_on", {"code": True}, False),
    ("robot/power_on", {"code": 0.0}, False),
    ("robot/power_on", {"code": 1, "status": 0}, False),
    ("robot/power_on", {"code": 0, "error_code": 1}, False),
    ("robot/power_on", {"code": 0, "ok": False}, False),
])
def test_head_websocket_acknowledgement(session, method, result, accepted):
    session.socket.receive_json.return_value = {"id": 1, "result": result}
    request = session.rpc(method, {"group": 4} if method == "robot/power_on" else {})
    if accepted:
        assert asyncio.run(request) == result
    else:
        with pytest.raises(InexRpcError):
            asyncio.run(request)


@pytest.mark.parametrize("side, axes", [("left", 7), ("right", 7), ("body", 4)])
@pytest.mark.parametrize("ack, accepted", [
    ({}, False), ({"ok": False}, False), ({"status": 1}, False),
    ({"status": 0}, True), ({"error_code": 0}, True),
])
def test_head_soft_limit_exception_does_not_relax_joint_checks(side, axes, ack, accepted):
    client = joint_controller.InexSession(side)
    client.owned = True
    client.socket = Mock(send_json=AsyncMock())
    result = {"n": axes, "q_min_deg": [-1] * axes, "q_max_deg": [1] * axes, **ack}
    client.receive = AsyncMock(return_value={"id": 1, "result": result})
    if accepted:
        assert asyncio.run(client.soft_limits()) == ((-1, 1),) * axes
    else:
        with pytest.raises(RuntimeError, match="robot/get_soft_limits"):
            asyncio.run(client.soft_limits())


@pytest.mark.parametrize("reply, head_accepts, joint_accepts", [
    ({"motion_mode": 1, "motion_active": 1}, True, False),
    ({"motion_mode": 1, "motion_active": False}, False, False),
    ({"status": 0}, True, True),
    ({"status": 1}, False, False),
])
def test_head_halt_acknowledgement_does_not_relax_joint_protocol(session, reply, head_accepts, joint_accepts):
    # This checks the provisional acknowledgement only, not standstill.
    frame = {"id": 1, "result": reply}
    session.socket.receive_json.return_value = frame
    joint = joint_controller.InexSession("left")
    joint.owned = True
    joint.socket = Mock(send_json=AsyncMock())
    joint.receive = AsyncMock(return_value=frame)
    for request, accepts in ((session.request_halt, head_accepts), (joint.halt, joint_accepts)):
        if accepts:
            asyncio.run(request())
        else:
            with pytest.raises(RuntimeError):
                asyncio.run(request())


def test_power_error_message_is_transport_neutral():
    with pytest.raises(InexRpcError, match="iNex 上电失败") as exc:
        checked_result("robot/power_on", {"result": {"code": 7}})
    assert "头部" not in str(exc.value)


@pytest.mark.parametrize("method", ["robot/set_motion_profile", "robot/halt"])
@pytest.mark.parametrize("result", [
    {}, {"status": False}, {"error_code": 0.0}, {"reject_reason": False}, {"ok": False},
])
def test_teaching_keeps_legacy_replies_without_relaxing_head_checks(session, method, result):
    reply = {"id": 1, "result": result}
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value=reply))
    client = TeachSession(socket, "left")
    client.owned = True
    assert asyncio.run(client.rpc(method, {"part": 1})) == result
    session.socket.receive_json.return_value = reply
    with pytest.raises(InexRpcError):
        asyncio.run(session.rpc(method, {"part": 3}))


@pytest.mark.parametrize("result", [{"status": 1}, {"error_code": -1}, {"reject_reason": 2}])
def test_teaching_still_rejects_failure_codes(result):
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value={"id": 1, "result": result}))
    with pytest.raises(RuntimeError, match="robot/set_motion_profile"):
        asyncio.run(TeachSession(socket, "left").profile(1))


def test_teaching_preserves_data_only_soft_limits_reply():
    result = {"n": 7, "q_min_deg": [-1.0] * 7, "q_max_deg": [1.0] * 7}
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(
        return_value={"id": 1, "result": result}))
    client = TeachSession(socket, "left")
    client.owned = True
    assert asyncio.run(client.rpc("robot/get_soft_limits", {"part": 1})) == result


def test_teaching_preserves_empty_waypoint_ack():
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(
        return_value={"id": 1, "result": {}}))
    client = TeachSession(socket, "left")
    client.owned = True
    assert asyncio.run(client.rpc("robot/load_joint_waypoints", {"part": 1, "waypoints": []})) == {}


def test_head_accepts_data_only_soft_limits_reply():
    result = {"n": 2, "q_min_deg": [-90.0, -30.0], "q_max_deg": [90.0, 30.0]}
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(
        return_value={"id": 1, "result": result}))
    client = InexHeadSession(socket, threading.Event())
    client.owned = True
    client.next_beat = float("inf")
    assert asyncio.run(client.head_limits()) == ((-90.0, 90.0), (-30.0, 30.0))


def test_head_rejects_profile_ack_without_motion_status():
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(
        return_value={"id": 1, "result": {}}))
    client = InexHeadSession(socket, threading.Event())
    client.owned = True
    client.next_beat = float("inf")
    with pytest.raises(InexRpcError, match="robot/set_motion_profile"):
        asyncio.run(client.rpc("robot/set_motion_profile", {"part": 3, "profile": 1}))


def test_limits_data_does_not_acknowledge_a_motion_command():
    with pytest.raises(InexRpcError, match="robot/load_joint_waypoints"):
        checked_result("robot/load_joint_waypoints", {"result": {"max_waypoints": 20}})


def test_release_matches_ids_and_requires_fresh_status(session):
    session.socket.receive_json.side_effect = [
        {"method": "session/control", "params": {"mine": False}},
        {"id": 1, "result": {}},
        {"id": 1, "result": {"mine": False}},
        {"id": 2, "result": {"mine": True}},
    ]
    with pytest.raises(RuntimeError, match="cannot confirm"):
        asyncio.run(session.release_lease())
    assert [c.args[0]["method"] for c in session.socket.send_json.await_args_list] == [
        "session/release", "session/status",
    ]
    assert not session.owned


def test_release_and_status_use_the_shared_deadlines(monkeypatch, session):
    clock = Mock()
    clock.monotonic.return_value = 0
    monkeypatch.setattr(inex_session, "time", clock)
    client = session
    socket = client.socket
    received = []

    async def delayed_reply(timeout):
        request = socket.send_json.await_args.args[0]
        method = request["method"]
        received.append((method, timeout))
        # Release may take longer than a normal head RPC.
        if len(received) in (1, 3):
            clock.monotonic.return_value += 4 if method == "session/release" else 1
            return {"method": JOINT, "params": {}}
        return {"id": request["id"], "result": {"mine": False} if method == "session/status" else {}}

    socket.receive_json = delayed_reply
    asyncio.run(client.release_lease())
    release = joint_controller.LEASE_RELEASE_TIMEOUT_S
    status = joint_controller.RPC_REPLY_TIMEOUT_S
    assert release == 12 and status == 2
    assert received == [("session/release", release), ("session/release", release - 4),
                        ("session/status", status), ("session/status", status - 1)]
    assert not client.owned and not client.pending


@pytest.mark.parametrize("result", [{}, {"status": 0}, {"mine": True}, {"mine": False}])
def test_teaching_heartbeat_preserves_explicit_loss_rule(result):
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value={"id": 1, "result": result}))
    client = TeachSession(socket, "left")
    client.owned = True
    client.wait_for = AsyncMock()
    if result.get("mine") is not False:
        asyncio.run(client.refresh())
        client.wait_for.assert_awaited_once()
        assert client.owned
    else:
        with pytest.raises(RuntimeError, match="操控权已转移"):
            asyncio.run(client.refresh())
        client.wait_for.assert_not_awaited()
        assert not client.owned
    socket.send_json.assert_awaited_once()
    assert socket.send_json.await_args.args[0]["method"] == "session/heartbeat"


def test_empty_heartbeat_is_still_rejected_by_head(session):
    session.socket.receive_json.return_value = {"id": 1, "result": {}}
    with pytest.raises(RuntimeError, match="无法确认 iNex 控制权"):
        asyncio.run(session.renew_lease())


def test_halt_does_not_queue_a_heartbeat_before_its_reply():
    socket = Mock(send_json=AsyncMock(), receive_json=AsyncMock(return_value={"id": 1, "result": {"status": 0}}))
    client = InexHeadSession(socket, threading.Event())
    client.owned = True
    asyncio.run(client.request_halt())
    socket.send_json.assert_awaited_once()
    assert socket.send_json.await_args.args[0]["method"] == "robot/halt"


def test_cancel_during_heartbeat_send_still_stops_the_reader(session):
    async def run():
        reader = asyncio.current_task()

        async def send(request):
            # Cancel the reader on the same loop turn that send finishes.
            asyncio.get_running_loop().call_soon(reader.cancel)

        async def receive(timeout):
            await asyncio.sleep(0)
            return {"id": 1, "result": {"mine": True}}

        session.socket.send_json.side_effect = send
        session.socket.receive_json.side_effect = receive
        await session.rpc("session/heartbeat", {})

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(run())
    assert not session.pending


def test_send_timeout_cleans_up_the_writer(session):
    stopped = asyncio.Event()

    async def blocked(request):
        try:
            await asyncio.Future()
        finally:
            stopped.set()

    session.socket.send_json.side_effect = blocked
    with pytest.raises(TimeoutError, match="send timeout during session/heartbeat"):
        asyncio.run(session.rpc("session/heartbeat", {}, timeout=0.01))
    assert stopped.is_set() and not session.pending
    session.socket.receive_json.assert_not_called()


@pytest.mark.parametrize("broadcast", [{"owner_name": "HMI"}, {"held": True}, {"mine": True}])
def test_control_broadcast_without_explicit_loss_keeps_lease(session, broadcast):
    session.socket.receive_json.side_effect = [
        {"method": "session/control", "params": broadcast},
        {"id": 1, "result": {"mine": True}},
        {"id": 2, "result": {"mine": True, "held": True}},
    ]
    asyncio.run(session.renew_lease())
    assert [call.args[0]["method"] for call in session.socket.send_json.await_args_list] == [
        "session/heartbeat", "session/status",
    ]
    assert session.owned and not session.pending


def test_takeover_blocks_halt_and_release(session):
    session.socket.receive_json.return_value = {"method": "session/control", "params": {"mine": False}}
    with pytest.raises(RuntimeError):
        asyncio.run(session.receive(1))
    assert not session.owned
    with pytest.raises(RuntimeError, match="lease is not held"):
        asyncio.run(session.request_halt())
    asyncio.run(session.release_lease())
    session.socket.send_json.assert_not_called()
