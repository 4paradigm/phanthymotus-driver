"""M20 relative navigation, using the real binary framing and no robot."""

import socket
import threading
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock, patch

import pytest

from deep_robotics.lynx_m20 import basic_server as protocol


def client(timeout=1.5):
    return protocol.BasicServerClient({"basic_server": {"host": "127.0.0.1", "timeout": timeout}})


def test_cancel_can_use_the_same_connection_before_the_goal_replies():
    native = client()
    local, robot = socket.socketpair()
    with local, robot, ThreadPoolExecutor(max_workers=1) as pool:
        native._tcp = local
        robot.settimeout(2)
        sent = native.submit_navigation_goal({"Value": 0, "AngleYaw": 1.25})
        assert sent["state"] == "submitted"
        cancel = pool.submit(native.request, 1004, 1)
        decoder = protocol.StreamDecoder()
        requests = []
        while len(requests) < 2:
            chunk = robot.recv(4096)
            assert chunk
            requests.extend(decoder.feed(chunk))
        assert [p["PatrolDevice"]["Type"] for _, p in requests] == [1003, 1004]
        assert requests[0][0] == sent["request_id"]
        assert requests[0][1]["PatrolDevice"]["Items"]["AngleYaw"] == 1.25
        assert native.navigation_goal_feedback()["reply_state"] == "pending"
        robot.sendall(protocol.encode_frame(requests[1][0], 1004, 1, {"ErrorCode": 0}))
        assert cancel.result(timeout=2)["PatrolDevice"]["Items"] == {"ErrorCode": 0}
        assert native.navigation_goal_feedback()["reply_state"] == "pending"


@pytest.mark.parametrize("goal_first", [True, False])
def test_late_goal_frame_and_query_reply_in_one_read(goal_first):
    native = client()
    native._tcp = wire = Mock()
    goal_id = native.submit_navigation_goal({"Value": 0})["request_id"]
    wire.recv.assert_not_called()
    query = protocol.encode_frame(goal_id + 1, 1007, 1, {"Status": 0})
    goal = protocol.encode_frame(goal_id, 1003, 1, {"Value": 0, "ErrorCode": 0x2302})
    prefix = protocol.encode_frame(goal_id, 1007, 1, {"Status": 4})
    packet = prefix + (goal + query if goal_first else query + goal)
    wire.recv.side_effect = [packet[:9], packet[9:]]
    assert native.request(1007, 1)["PatrolDevice"]["Items"]["Status"] == 0
    feedback = native.navigation_goal_feedback()
    assert feedback["request_id"] == goal_id
    assert feedback["reply_state"] == "received"
    assert feedback["reply"]["PatrolDevice"]["Items"]["ErrorCode"] == 0x2302
    native.close()
    assert native.navigation_goal_feedback()["reply_state"] == "received"


@pytest.mark.parametrize("legacy", [False, True])
def test_wrapped_id_does_not_match_a_previous_pending_goal(legacy):
    native = client()
    native._tcp = wire = Mock()
    if legacy:
        wire.recv.side_effect = TimeoutError()
        with pytest.raises(TimeoutError):
            native.request(1003, 1, {"Value": 0})
        wire.recv.side_effect = None
    else:
        native.submit_navigation_goal({"Value": 0})
    stale = protocol.decode_frame(wire.sendall.call_args.args[0])[0]
    native._message_id = (stale - 1) & 0xFFFF
    current = native.submit_navigation_goal({"Value": 0})["request_id"]
    assert current != stale
    wire.recv.return_value = (
        protocol.encode_frame(stale, 1003, 1, {"ErrorCode": 0x2300})
        + protocol.encode_frame(current, 1007, 2, {"Location": 0})
        + protocol.encode_frame(current + 1, 1007, 1, {"Status": 3})
    )
    native.request(1007, 1)
    assert native.navigation_goal_feedback() == {
        "request_id": current, "target_value": 0, "reply_state": "pending",
    }
    wire.recv.return_value = b""
    with pytest.raises(ConnectionError):
        native.request(1007, 1)
    assert native.navigation_goal_feedback()["reply_state"] == "connection_lost"
    wire.close.assert_called_once()


def test_cancel_during_connect_is_checked_under_lock_before_any_write():
    native = client()
    wire = Mock()
    connecting, cancelled = threading.Event(), threading.Event()

    def connect(*args, **kwargs):
        connecting.set()
        assert cancelled.wait(2)
        return wire

    def guard():
        assert native._tcp_lock.locked() and native._tcp is wire
        if cancelled.is_set():
            raise ValueError("cancelled")

    with patch.object(socket, "create_connection", connect), ThreadPoolExecutor(1) as pool:
        future = pool.submit(native.submit_navigation_goal, {"Value": 0}, before_send=guard)
        assert connecting.wait(2)
        cancelled.set()
        with pytest.raises(ValueError, match="cancelled"):
            future.result(timeout=2)
    wire.sendall.assert_not_called()
    assert native.navigation_goal_feedback() is None
    # A rejected guard leaves the session reusable, without replaying the rejected goal.
    native.submit_navigation_goal({"Value": 0, "PosX": 2})
    wire.sendall.assert_called_once()
    assert protocol.decode_frame(wire.sendall.call_args.args[0])[1]["PatrolDevice"]["Items"]["PosX"] == 2


def test_tcp_queue_has_a_deadline_and_does_not_write_after_timeout():
    native = client(timeout=0.005)
    native._tcp = wire = Mock()
    with native._tcp_lock, pytest.raises(TimeoutError):
        native.submit_navigation_goal({"Value": 0})
    wire.sendall.assert_not_called()
    assert native.navigation_goal_feedback() is None


def test_unrelated_frames_do_not_reset_response_deadline():
    native = client(timeout=0.5)
    native._tcp = wire = Mock()
    wire.recv.return_value = protocol.encode_frame(98, 1007, 1, {"Status": 4})
    with patch.object(protocol, "time") as clock, pytest.raises(TimeoutError):
        clock.monotonic.side_effect = [10, 10, 10.2, 10.6]
        native.request(1007, 1)
    assert wire.recv.call_count == 2
    assert wire.settimeout.call_args.args[0] == pytest.approx(0.3)
    wire.sendall.assert_called_once()


def test_query_timeout_preserves_partial_goal_but_heartbeat_loss_invalidates_it():
    native = client()
    native._tcp = wire = Mock()
    goal_id = native.submit_navigation_goal({"Value": 0})["request_id"]
    late = protocol.encode_frame(goal_id, 1003, 1, {"Status": 4, "ErrorCode": 0x2300})
    heartbeat = protocol.encode_frame(goal_id + 2, 100, 100, {})
    wire.recv.side_effect = [late[:20], TimeoutError(), late[20:] + heartbeat, TimeoutError()]
    with pytest.raises(TimeoutError):
        native.request(1007, 1)
    assert native.navigation_goal_feedback()["reply_state"] == "pending"
    native.request(100, 100)
    assert native.navigation_goal_feedback()["reply_state"] == "received"
    native.submit_navigation_goal({"Value": 0})
    with pytest.raises(TimeoutError):
        native.request(100, 100)
    assert native.navigation_goal_feedback()["reply_state"] == "connection_lost"
    wire.close.assert_called_once()


def test_partial_write_closes_transport_without_retry_and_shutdown_is_final():
    native = client()
    native._tcp = wire = Mock()
    wire.sendall.side_effect = TimeoutError()
    with pytest.raises(TimeoutError):
        native.submit_navigation_goal({"Value": 0})
    wire.sendall.assert_called_once()
    wire.close.assert_called_once()
    assert native.navigation_goal_feedback() is None
    native.close()
    with patch.object(socket, "create_connection") as connect, patch.object(socket, "socket") as udp:
        with pytest.raises(ConnectionError):
            native.submit_navigation_goal({"Value": 0})
        with pytest.raises(ConnectionError):
            native.request(1007, 2)
        with pytest.raises(ConnectionError):
            native.send_velocity(25, {"X": 1})
        connect.assert_not_called()
        udp.assert_not_called()
