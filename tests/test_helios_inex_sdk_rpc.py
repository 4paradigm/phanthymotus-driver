import struct
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rokae.helios.inex_sdk_rpc import InexRpcError, InexSdkRpc, MotionReply, decode_arm_plan_feedback
from rokae.helios.inex_sdk_worker import serve


WIRE = SimpleNamespace(FMT_MOTION_REP="<IIIII", FMT_WP_LOAD_REP="<II", FMT_PART="<I",
                       FMT_HALT="<II", FMT_START_WP="<II", FMT_JOINT_WP_ENTRY="<6d6d7dd",
                       PLAN_MAX_WAYPOINTS=256)
HALT = "robot/halt"


def test_native_halt_acceptance_reports_braking_without_claiming_stop():
    client = Mock()
    client.call_rpc.return_value = (0, struct.pack(WIRE.FMT_MOTION_REP, 1, 1, 0, 0, 0))
    reply = InexSdkRpc(client, WIRE).motion(HALT, b"request")
    assert reply == MotionReply(mode=1, active=True)
    client.call_rpc.assert_called_once_with(HALT, b"request", 5000)


@pytest.mark.parametrize("raw,reason", [
    (struct.pack(WIRE.FMT_MOTION_REP, 0, 0, 1, 5, 0), "controller rejected"),
    (struct.pack("<II", 0, 0), "invalid native SDK reply"),
])
def test_native_halt_requires_the_controller_acknowledgement(raw, reason):
    client = Mock()
    client.call_rpc.return_value = (0, raw)
    with pytest.raises(InexRpcError, match=reason):
        InexSdkRpc(client, WIRE).motion(HALT, b"request")
    assert client.call_rpc.call_count == 1


@pytest.mark.parametrize("transport_failure", [TimeoutError(), (4, b"")])
def test_ambiguous_native_waypoint_load_is_never_retried(transport_failure):
    client = Mock()
    if isinstance(transport_failure, Exception):
        client.call_rpc.side_effect = transport_failure
    else:
        client.call_rpc.return_value = transport_failure
    with pytest.raises(InexRpcError, match=r"robot/load_joint_waypoints: .*outcome unconfirmed"):
        InexSdkRpc(client, WIRE).load_waypoints(b"request")
    assert client.call_rpc.call_count == 1


def test_native_plan_status_distinguishes_arms_without_using_global_for_arm_state():
    def part(id_, state, total):
        return struct.pack("<6I2d", id_, 3, state, 0, 0, total, 0.0, 0.0)

    raw = struct.pack("<QI4x", 42, 1) + part(0, 0, 0) + part(3, 0, 0) + part(1, 2, 1) + part(2, 0, 0)
    left = decode_arm_plan_feedback(raw, "left")
    right = decode_arm_plan_feedback(raw, "right")
    assert (left.sequence, left.planner_state, left.waypoint_total) == (42, 2, 1)
    assert (right.global_active, right.planner_state, right.waypoint_total) == (1, 0, 0)
    with pytest.raises(InexRpcError, match="expected 176 bytes"):
        decode_arm_plan_feedback(raw[:-1], "right")


def test_native_commands_only_address_requested_arm_and_do_not_loop():
    client = Mock()
    client.call_rpc.return_value = (0, struct.pack("<IIIII", 0, 0, 0, 0, 0))
    rpc = InexSdkRpc(client, WIRE)
    rpc.start_waypoints("right")
    rpc.halt("right")
    rpc.resume_waypoints("right")
    assert [call.args[:2] for call in client.call_rpc.call_args_list] == [
        ("robot/start_joint_waypoint_path", b"\x02\0\0\0\0\0\0\0"),
        ("robot/halt", b"\x02\0\0\0\0\0\0\0"),
        ("robot/resume_joint_waypoint_path", b"\x02\0\0\0"),
    ]


def test_native_cancel_ack_does_not_replace_selected_arm_queue_feedback():
    def part(id_, mode, total):
        return struct.pack("<6I2d", id_, mode, 0, 0, 0, total, 0.0, 0.0)

    def status(seq, total):
        return struct.pack("<QI4x", seq, 0) + part(0, 0, 0) + part(3, 0, 0) + part(1, 3, 2) + part(2, 0, total)

    client = Mock()
    client.call_rpc.side_effect = [
        (0, struct.pack("<5Ii", 0, 0, 0, 0, 0, 0)), (0, status(10, 1)), (0, status(11, 0)),
    ]
    rpc = InexSdkRpc(client, WIRE)
    rpc.cancel_waypoints("right")
    assert not rpc.query_plan("right").queue_is_cleared
    assert rpc.query_plan("right").queue_is_cleared
    assert [call.args[:2] for call in client.call_rpc.call_args_list] == [
        ("plan/cancel", b"\x02\0\0\0"),
        ("plan/query_status", b"\x02\0\0\0"),
        ("plan/query_status", b"\x02\0\0\0"),
    ]


def test_native_cancel_rejects_nonzero_error_code_even_if_status_is_zero():
    client = Mock()
    client.call_rpc.return_value = (0, struct.pack("<5Ii", 0, 0, 0, 0, 0, -123))
    with pytest.raises(InexRpcError, match="error_code=-123"):
        InexSdkRpc(client, WIRE).cancel_waypoints("left")
    assert client.call_rpc.call_count == 1


def test_worker_query_returns_selected_arm_planner_state():
    header = struct.pack("<QI4x", 7, 1)
    body, head, right = (struct.pack("<6I2d", part, 0, 0, 0, 0, 0, 0, 0) for part in (0, 3, 2))
    left = struct.pack("<6I2d", 1, 3, 1, 0, 0, 1, 0.1, 2.0)
    client = Mock()
    client.connect.return_value = 0
    client.call_rpc.return_value = (0, header + body + head + left + right)
    replies = []
    serve(client, WIRE, "left", ['["query", []]'], replies.append)
    assert replies == [{"ready": True}, {"result": {
        "queue_is_cleared": False, "sequence": 7, "planner_state": 1, "global_active": 1, "last_fault": 0,
    }}]
    client.call_rpc.assert_called_once_with("plan/query_status", struct.pack("<I", 1), 2000)


def test_worker_encodes_one_waypoint_for_its_bound_arm():
    client = Mock()
    client.connect.return_value = 0
    client.call_rpc.return_value = (0, bytes(8))
    replies = []
    serve(client, WIRE, "right", ['["load", [[1,2,3,4,5,6,7], 0.1]]'], replies.append)
    assert replies == [{"ready": True}, {"result": {}}]
    service, request, timeout = client.call_rpc.call_args.args
    assert (service, timeout) == ("robot/load_joint_waypoints", 2000)
    assert struct.unpack_from("<II", request) == (2, 1)
    assert struct.unpack_from(WIRE.FMT_JOINT_WP_ENTRY, request, 8)[12:] == (1, 2, 3, 4, 5, 6, 7, 0)
    assert len(request) == 8 + 160 * 256 + 8
    assert struct.unpack_from("<d", request, len(request) - 8) == (0.1,)
    client.disconnect.assert_called_once()
