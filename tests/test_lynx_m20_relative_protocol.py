"""M20 relative navigation, using the real binary framing and no robot."""

import socket
import threading
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from unittest.mock import Mock, patch

import pytest

from deep_robotics.lynx_m20 import basic_server as protocol


def client(timeout=1.5):
    return protocol.BasicServerClient({"basic_server": {"host": "127.0.0.1", "timeout": timeout}})


@pytest.mark.parametrize("kind, fields", [
    ((1007, 1), {"Value": 0, "Status": 0, "ErrorCode": 0}),
    ((1007, 2), {"Location": 0, "PosX": 1.2, "PosY": -0.4, "PosZ": 0, "Yaw": 0.8}),
    ((2002, 1), {"Location": 1, "ObsState": 0}),
])
@pytest.mark.parametrize("split", [False, True])
def test_navigation_queries_wait_for_matching_data_after_ack(kind, fields, split):
    native = client()
    native._tcp = wire = Mock()
    first = (protocol.encode_frame(1, *kind, {"ErrorCode": 0, "ErrorMessage": "Success"})
             + protocol.encode_frame(1, *kind, {"ErrorCode": 0})
             + protocol.encode_frame(2, *kind, {"ErrorCode": 0xE00A})
             + protocol.encode_frame(1, 1002, 6, {"HES": 1}))
    second = protocol.encode_frame(1, *kind, fields)
    wire.recv.side_effect = [first + second[:8], second[8:]] if split else [first + second]
    assert native.request(*kind)["PatrolDevice"]["Items"] == fields
    assert native.latest_estop()[1]["PatrolDevice"]["Items"]["HES"] == 1
    wire.sendall.assert_called_once()


@pytest.mark.parametrize("bad", [
    {"ErrorCode": 0xE003}, {"ErrorCode": False}, {"ErrorCode": "0"},
    {"ErrorCode": 0, "ErrorMessage": "Failure"}, {"ErrorCode": 0, "Yaw": 0}, {},
])
def test_query_does_not_skip_a_rejection_or_malformed_data(bad):
    native = client()
    native._tcp = wire = Mock()
    wire.recv.return_value = (protocol.encode_frame(1, 1007, 2, {"ErrorCode": 0})
                              + protocol.encode_frame(1, 1007, 2, bad))
    assert native.request(1007, 2)["PatrolDevice"]["Items"] == bad
    wire.recv.assert_called_once()


@pytest.mark.parametrize("rejection_first", [True, False])
def test_query_rejection_takes_precedence_in_the_same_read(rejection_first):
    native = client()
    native._tcp = wire = Mock()
    good = protocol.encode_frame(1, 2002, 1, {"Location": 0})
    bad = protocol.encode_frame(1, 2002, 1, {"ErrorCode": 0xE00A})
    wire.recv.return_value = bad + good if rejection_first else good + bad
    assert native.request(2002, 1)["PatrolDevice"]["Items"] == {"ErrorCode": 0xE00A}


@pytest.mark.parametrize("kind, first, second", [
    ((1007, 2), {"Location": 0}, {"Location": 1}),
    ((2002, 1), {"Location": 0}, {"Location": False}),
    ((1007, 1), {"Value": 0, "Status": 3, "ErrorCode": 0},
     {"Value": 0, "Status": 4, "ErrorCode": 0x2302}),
])
def test_conflicting_business_frames_for_the_same_query_fail_closed(kind, first, second):
    native = client()
    native._tcp = wire = Mock()
    wire.recv.side_effect = [protocol.encode_frame(1, *kind, first) + protocol.encode_frame(1, *kind, second)]
    with pytest.raises(ValueError, match="同编号"):
        native.request(*kind)
    wire.sendall.assert_called_once()


@pytest.mark.parametrize("socket_timeout", [True, False])
def test_query_ack_alone_cannot_extend_deadline_or_trigger_replay(socket_timeout):
    native = client(timeout=0.5)
    native._tcp = wire = Mock()
    ack = protocol.encode_frame(1, 1007, 2, {"ErrorCode": 0, "ErrorMessage": "Success"})
    wire.recv.side_effect = [ack, TimeoutError() if socket_timeout else ack]
    with patch.object(protocol, "time") as clock, pytest.raises(TimeoutError, match="1007/2.*仅收到受理确认"):
        clock.monotonic.side_effect = [10.0, 10.0, 10.3, 10.6]
        native.request(1007, 2)
    assert wire.recv.call_count == 2
    assert wire.settimeout.call_args.args[0] == pytest.approx(0.2)
    wire.sendall.assert_called_once()


@pytest.mark.parametrize("kind", [(100, 100), (1004, 1), (1003, 1), (2002, 2), (1007, 3)])
def test_other_commands_still_accept_immediate_ack(kind):
    native = client()
    native._tcp = wire = Mock()
    ack = {"ErrorCode": 0, "ErrorMessage": "Success"}
    wire.recv.side_effect = [protocol.encode_frame(1, *kind, ack)]
    assert native.request(*kind)["PatrolDevice"]["Items"] == ack


@pytest.mark.parametrize("cancel", [True, False])
def test_write_context_is_entered_after_last_shutdown_check_and_covers_sendall(cancel):
    native = client()
    native._tcp = wire = Mock()
    events = []

    @contextmanager
    def commit():
        events.append("enter")
        if cancel:
            raise ValueError("cancelled")
        yield
        events.append("leave")

    def before_send():
        events.append("guard")
        return commit()

    def check():
        events.append("check")
        return False

    native._stop.is_set = check
    wire.sendall.side_effect = lambda frame: events.append("write")
    if cancel:
        with pytest.raises(ValueError, match="cancelled"):
            native.submit_navigation_goal({"Value": 0}, before_send=before_send)
        wire.sendall.assert_not_called()
        assert native.navigation_goal_feedback() is None
    else:
        native.submit_navigation_goal({"Value": 0}, before_send=before_send)
    assert events == ["check", "guard", "check", "enter"] + ([] if cancel else ["write", "leave"])


@pytest.mark.parametrize("status", [2, 3])
def test_only_matching_progress_confirms_active_until_terminal_or_disconnect(status):
    native = client()
    native._tcp = wire = Mock()
    goal = native.submit_navigation_goal({"Value": 0})["request_id"]
    fields = {"Value": 0, "Status": status, "ErrorCode": 0}
    assert not native.navigation_goal_feedback().get("active_confirmed")
    wire.recv.side_effect = [
        protocol.encode_frame(goal + 5, 1003, 1, fields) + protocol.encode_frame(goal + 1, 1007, 1, fields),
        protocol.encode_frame(goal, 1003, 1, fields) + protocol.encode_frame(goal + 2, 100, 100),
        protocol.encode_frame(goal + 3, 100, 100)
        + protocol.encode_frame(goal, 1003, 1, {"Status": 4, "Value": 0, "ErrorCode": 0x2300}),
    ]
    native.request(1007, 1)
    assert not native.navigation_goal_feedback().get("active_confirmed")
    native.request(100, 100)
    assert native.navigation_goal_feedback()["active_confirmed"] is True
    native.request(100, 100)
    assert native.navigation_goal_feedback()["reply_state"] == "received"
    assert not native.navigation_goal_feedback().get("active_confirmed")
    another = native.submit_navigation_goal({"Value": 0})["request_id"]
    wire.recv.side_effect = [protocol.encode_frame(another, 1003, 1, fields)
                             + protocol.encode_frame(another + 1, 100, 100)]
    native.request(100, 100)
    assert native.navigation_goal_feedback()["active_confirmed"] is True
    native.close()
    assert not native.navigation_goal_feedback().get("active_confirmed")


@pytest.mark.parametrize("bad", [
    {"ErrorCode": 0}, {"ErrorCode": 0xA341}, {"Status": 3, "ErrorCode": 0},
    {"Value": 0, "Status": 3, "ErrorCode": False}, {"Value": 0, "ErrorCode": 0, "Status": 0},
    {"Value": 0, "Status": 3.0, "ErrorCode": 0}, {"Value": False, "Status": 3, "ErrorCode": 0},
    {"Value": 1, "Status": 3, "ErrorCode": 0},
])
def test_ambiguous_progress_or_rejection_cannot_preserve_confirmation(bad):
    native = client()
    native._tcp = wire = Mock()
    goal = native.submit_navigation_goal({"Value": 0})["request_id"]
    wire.recv.side_effect = [
        protocol.encode_frame(goal, 1003, 1, {"Value": 0, "Status": 2, "ErrorCode": 0})
        + protocol.encode_frame(goal + 1, 100, 100),
        protocol.encode_frame(goal, 1003, 1, bad) + protocol.encode_frame(goal + 2, 100, 100),
    ]
    native.request(100, 100)
    assert native.navigation_goal_feedback()["active_confirmed"] is True
    native.request(100, 100)
    assert not native.navigation_goal_feedback().get("active_confirmed")


@pytest.mark.parametrize("intervening", [
    {"Value": 0, "Status": 0, "ErrorCode": 0},
    {"Value": 0, "Status": 4, "ErrorCode": 0x2300},
    {"Value": 1, "Status": 3, "ErrorCode": 0},
    {"Value": False, "Status": 3, "ErrorCode": 0},
    {"Value": 0, "Status": 3.0, "ErrorCode": 0},
    {"Value": 0, "Status": 3, "ErrorCode": False},
    {"Status": 3, "ErrorCode": 0},
    {"ErrorCode": 0xE00A}, {},
])
def test_global_status_can_revoke_but_never_restore_goal_ownership(intervening):
    native = client()
    native._tcp = wire = Mock()
    goal = native.submit_navigation_goal({"Value": 0})["request_id"]
    running = {"Value": 0, "Status": 3, "ErrorCode": 0}
    wire.recv.side_effect = [
        protocol.encode_frame(goal, 1003, 1, running)
        + protocol.encode_frame(goal + 1, 1007, 1, {"ErrorCode": 0, "ErrorMessage": "Success"})
        + protocol.encode_frame(goal + 1, 1007, 1, dict(running, Status=2)),
        protocol.encode_frame(goal + 2, 1007, 1, intervening),
        protocol.encode_frame(goal + 3, 1007, 1, running),
    ]
    native.request(1007, 1)
    assert native.navigation_goal_feedback()["active_confirmed"] is True
    native.request(1007, 1)
    assert not native.navigation_goal_feedback().get("active_confirmed")
    native.request(1007, 1)
    feedback = native.navigation_goal_feedback()
    assert feedback["reply_state"] == "pending" and not feedback.get("active_confirmed")


@pytest.mark.parametrize("partial", [
    {"ControlUsageMode": 1, "ErrorCode": 0},
    {"BasicStatus": {"ControlUsageMode": 1}, "ErrorCode": 0},
    {"BasicStatus": {"ControlUsageMode": 1, "ErrorCode": 0}},
    {"ControlUsageMode": 1, "BasicStatus": {"ControlUsageMode": 1}},
    {"ErrorCode": 0, "ErrorMessage": "Success", "BasicStatus": {"ControlUsageMode": 1}},
])
def test_successful_mode_update_keeps_original_hes_and_time(partial):
    native = client()
    with patch.object(protocol.time, "monotonic", return_value=10.0) as clock:
        for prior in (0, 1, False):
            clock.return_value = 10.0
            native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, {"HES": prior}))[1])
            sample = native.latest_estop()
            clock.return_value = 13.0
            native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, partial))[1])
            assert native.latest_usage_mode() == (13.0, 1)
            assert native.latest_estop() == sample


@pytest.mark.parametrize("inner", [False, True])
@pytest.mark.parametrize("fields", [{"HES": 0}, {"Gait": 0x3002}, {"HES": 0, "Gait": 0x3002}])
def test_failed_report_cannot_refresh_mode_or_clear_hes(inner, fields):
    native = client()
    failure = dict(fields, ControlUsageMode=1, ErrorCode=0, ErrorMessage="Failure")
    for report in ({"HES": 1}, {"BasicStatus": failure} if inner else failure):
        native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, report))[1])
    assert native.latest_estop() == (None, {"state": "invalid"})
    assert native.latest_usage_mode() == (None, None)


@pytest.mark.parametrize("code", [1, False, "0", None, 0.0])
def test_bad_nested_status_cannot_clear_estop_or_supply_navigation_mode(code):
    native = client()
    for report in ({"HES": 1}, {"ErrorCode": 0, "BasicStatus": {
            "HES": 0, "ErrorCode": code, "ControlUsageMode": 1}}):
        native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, report))[1])
    assert native.latest_usage_mode() == (None, None)
    assert native.latest_estop() == (None, {"state": "invalid"})
    assert "1002:6" not in native.snapshot()["reports"]


@pytest.mark.parametrize("mode", [0, 1, 2])
def test_mode_only_report_does_not_invent_clear_or_refresh_estop(mode):
    native = client()
    partial = protocol.decode_frame(protocol.encode_frame(0, 1002, 6, {"ControlUsageMode": mode}))[1]
    native._remember(partial)
    assert native.latest_estop() == (None, {})
    for fields in ({"HES": 0}, {"HES": 1}, {"HES": False}):
        native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, fields))[1])
        sample = native.latest_estop()
        native._remember(partial)
        assert native.latest_estop() == sample


@pytest.mark.parametrize("mode", [0, 1, 2])
@pytest.mark.parametrize("nested", [False, True])
def test_mode_from_heartbeat_has_an_independent_clock_and_expires_on_disconnect(mode, nested):
    native = client()
    native._tcp = wire = Mock()
    assert native.latest_usage_mode() == (None, None)
    fields = {"ControlUsageMode": mode}
    update = {"BasicStatus": fields} if nested else fields
    wire.recv.side_effect = [
        protocol.encode_frame(0, 1002, 6, {"HES": 1}) + protocol.encode_frame(1, 100, 100),
        protocol.encode_frame(2, 100, 100) + protocol.encode_frame(0, 1002, 6, update),
        protocol.encode_frame(0, 1002, 6, {"BasicStatus": {"HES": 0, "Gait": 12290}})
        + protocol.encode_frame(3, 100, 100),
        b"",
    ]
    with patch.object(protocol.time, "monotonic", return_value=10.0) as clock:
        native.request(100, 100)
        veto = native.latest_estop()
        assert veto[0] == 10.0
        clock.return_value = 11.0
        native.request(100, 100)
        assert native.latest_usage_mode() == (11.0, mode)
        assert native.latest_estop() == veto
        clock.return_value = 13.0
        native.request(100, 100)
        assert native.latest_usage_mode() == (11.0, mode)
        assert native.latest_estop()[0] == 13.0
    with pytest.raises(ConnectionError):
        native.request(100, 100)
    assert native.latest_usage_mode() == (None, None)


@pytest.mark.parametrize("bad", [
    {"ControlUsageMode": True}, {"ControlUsageMode": "1"}, {"ControlUsageMode": 1.0},
    {"ControlUsageMode": -1}, {"ControlUsageMode": 3}, {"BasicStatus": {"ControlUsageMode": None}},
    {"ControlUsageMode": 1, "BasicStatus": {"ControlUsageMode": 0}},
    {"ControlUsageMode": 1, "BasicStatus": {"ControlUsageMode": True}},
    {"ControlUsageMode": 1, "BasicStatus": []}, {"ErrorCode": 1}, {"ErrorCode": False},
    {"ErrorCode": 1, "ControlUsageMode": 1},
    {"BasicStatus": {"ErrorCode": 1, "ControlUsageMode": 1}},
])
def test_bad_mode_cannot_reuse_previous_navigation_mode(bad):
    native = client()

    def push(items):
        native._remember(protocol.decode_frame(protocol.encode_frame(0, 1002, 6, items))[1])

    push({"ControlUsageMode": 1, "BasicStatus": {"ControlUsageMode": 1, "HES": 0}})
    assert native.latest_usage_mode()[1] == 1
    push(bad)
    assert native.latest_usage_mode() == (None, None)
    push({"BasicStatus": {"HES": 1}})
    assert native.latest_usage_mode() == (None, None)
    push({"BasicStatus": {"ControlUsageMode": 2, "HES": 1}})
    assert native.latest_usage_mode()[1] == 2
    assert native.latest_estop()[1]["PatrolDevice"]["Items"]["BasicStatus"]["HES"] == 1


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
    arrivals = iter((10.2, 10.6))

    def unrelated(_size):
        # Simulate packet arrival time independently of heartbeat cache reads.
        clock.monotonic.return_value = next(arrivals)
        return protocol.encode_frame(98, 1007, 1, {"Status": 4})

    wire.recv.side_effect = unrelated
    with patch.object(protocol, "time") as clock, pytest.raises(TimeoutError):
        clock.monotonic.return_value = 10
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


@pytest.mark.parametrize("progress", [{}, {"Status": 0}, {"Status": 2}, {"Status": 3}])
@pytest.mark.parametrize("same_read", [False, True])
def test_ack_and_progress_do_not_consume_the_matching_terminal_frame(progress, same_read):
    native = client()
    native._tcp = wire = Mock()
    goal = native.submit_navigation_goal({"Value": 0})["request_id"]
    ack = protocol.encode_frame(goal, 1003, 1, dict(progress, Value=0, ErrorCode=0))
    done = protocol.encode_frame(goal, 1003, 1, {"Status": 4, "Value": 0, "ErrorCode": 0x2300})
    beat = protocol.encode_frame(goal + 1, 100, 100)
    if same_read:
        wire.recv.return_value = ack + beat + done
    else:
        wire.recv.return_value = ack + beat
        native.request(100, 100)
        assert native.navigation_goal_feedback()["reply_state"] == "pending"
        wire.recv.return_value = done + protocol.encode_frame(goal + 2, 100, 100)
    native.request(100, 100)
    result = native.navigation_goal_feedback()
    assert result["reply_state"] == "received" and result["request_id"] == goal
    assert result["reply"] == protocol.decode_frame(done)[1]


@pytest.mark.parametrize("fields", [{"HES": 0}, {"BasicStatus": {"HES": 1}},
                                     {"HES": 0, "BasicStatus": {"HES": 1}}])
def test_basic_report_preserves_hes_for_guard_and_expires_on_disconnect(fields):
    native = client()
    native._tcp = wire = Mock()
    frame = protocol.encode_frame(0, 1002, 6, fields)
    wire.recv.side_effect = [protocol.encode_frame(1, 100, 100) + frame, b""]
    with patch.object(protocol.time, "monotonic", return_value=42.0):
        native.request(100, 100)
    original = protocol.decode_frame(frame)[1]
    assert native.latest_estop() == (42.0, original)
    assert native.snapshot()["reports"]["1002:6"] == original
    with patch.object(protocol.time, "monotonic", return_value=45.0):
        partial = {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": {"Gait": 0}}}}
        native._remember(partial)
        assert native.latest_estop() == (42.0, original)
        assert native.latest["1002:6"] == partial
    with pytest.raises(ConnectionError):
        native.request(100, 100)
    assert native.latest_estop() == (None, {})
    assert "1002:6" not in native.snapshot()["reports"]


@pytest.mark.parametrize("bad", [{}, {"HES": False}, {"BasicStatus": {"HES": "0"}},
                                  {"ControlUsageMode": False}, {"ControlUsageMode": 3},
                                  {"ControlUsageMode": 1, "HES": "0"}, {"ControlUsageMode": 1, "ErrorCode": 1},
                                  {"HES": 0, "ErrorCode": 57347}, {"BasicStatus": []}])
def test_invalid_basic_report_cannot_reuse_a_previously_clear_hes(bad):
    native = client()

    def push(items):
        native._remember({"PatrolDevice": {"Type": 1002, "Command": 6, "Items": items}})

    push({"HES": 0})
    assert native.latest_estop()[0] is not None
    push(bad)
    stamp, error = native.latest_estop()
    assert stamp is None and error["state"] in ("invalid", "error")
    assert "1002:6" not in native.snapshot()["reports"]
    push({"Gait": 1})
    assert native.latest_estop() == (stamp, error)
    push({"BasicStatus": {"HES": 1}})
    assert native.latest_estop()[1]["PatrolDevice"]["Items"]["BasicStatus"]["HES"] == 1


def test_guarded_global_cancel_never_reconnects_after_disconnect():
    native = client()
    native._tcp = wire = Mock()
    native.submit_navigation_goal({"Value": 0})
    wire.recv.return_value = b""
    with pytest.raises(ConnectionError):
        native.request(1007, 1)
    with patch.object(socket, "create_connection") as connect, pytest.raises(ConnectionError):
        native.request(1004, 1, before_send=lambda: None)
    connect.assert_not_called()
    assert native.navigation_goal_feedback()["reply_state"] == "connection_lost"
