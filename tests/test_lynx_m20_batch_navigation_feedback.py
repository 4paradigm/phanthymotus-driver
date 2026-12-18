"""M20 Pro navigation card tests with synthetic vendor replies."""

from __future__ import annotations

import socket
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

from test_lynx_m20_driver import m20, protocol

POSE = {"x": 0, "y": 2, "yaw": 0}


def _reply(request_type, command=1, **items):
    return {"PatrolDevice": {"Type": request_type, "Command": command, "Items": items}}


def _card(native=None):
    from common.vendor_runtime import DriverBundle

    if native is None:
        native = Mock(spec=protocol.BasicServerClient)
        native.navigation_goal_feedback.return_value = None
    return DriverBundle(
        [m20.M20ProNavigationPlugin(SimpleNamespace(native=native))]
    ), native


def test_canvas_default_is_read_only_and_lifecycle_sends_no_commands():
    bundle, native = _card()
    (tool,) = bundle.get_all_tools()
    schema = tool["inputSchema"]
    assert schema["properties"]["action"]["enum"][0] == "status"
    assert schema["properties"]["action"]["default"] == "status"
    actions = schema["x-action-params"]
    assert actions["status"]["readOnly"] is actions["pose"]["readOnly"] is True
    assert (
        actions["status"]["params"]
        == actions["pose"]["params"]
        == actions["cancel"]["params"]
        == []
    )
    labels = {
        entry["const"]: entry["title"]
        for entry in schema["properties"]["action"]["oneOf"]
    }
    assert labels["pose"] == "获取当前坐标"
    assert schema["properties"]["confirm"]["enum"] == [False, True]
    # Canvas serializes all selects, even hidden ones. Keep optional numeric
    # fields as number inputs so they cannot send an implicit string value.
    point_type = schema["properties"]["point_type"]
    assert point_type["type"] == "integer" and "enum" not in point_type
    assert (
        "confirm" in actions["goal"]["params"]
        and "confirm" in actions["localize"]["params"]
    )
    for action, state in (("start", "ready"), ("info", "ready"), ("stop", "idle")):
        assert bundle.dispatch("navigation", {"action": action}) == {"state": state}
    for action in ("goal", "localize"):
        for confirm in (False, "true", 1):
            assert (
                bundle.dispatch(
                    "navigation", {"action": action, **POSE, "confirm": confirm}
                )["state"]
                == "confirmation_required"
            )
    native.request.assert_not_called()
    native.submit_navigation_goal.assert_not_called()


def test_pose_reads_current_coordinates_in_radians_without_confirmation():
    bundle, native = _card()
    native.request.return_value = _reply(
        1007, 2, Location=0, PosX=0, PosY=-0.45, Yaw=-1.23456789
    )
    result = bundle.dispatch(
        "navigation", {"action": "pose", "x": 77, "confirm": False}
    )
    assert result["state"] == "reported"
    assert result["action"] == "pose"
    assert (result["x"], result["y"], result["yaw"], result["yaw_unit"]) == (
        0,
        -0.45,
        -1.23456789,
        "rad",
    )
    native.request.assert_called_once_with(1007, 2)
    native.submit_navigation_goal.assert_not_called()


def test_pose_never_exposes_coordinates_when_localization_or_data_is_invalid():
    bundle, native = _card()
    good = {"Location": 0, "PosX": 1.23, "PosY": -0.45, "Yaw": 1.57}
    cases = (
        (
            _reply(1007, 2, **{**good, "Location": 1}),
            "unavailable",
            "localization_lost",
        ),
        (
            _reply(1007, 2, **{**good, "Location": False}),
            "unavailable",
            "unknown_localization",
        ),
        (
            _reply(1007, 2, **{**good, "Location": None}),
            "unavailable",
            "unknown_localization",
        ),
        (_reply(1007, 2, Location=0, PosX=1, PosY=2), "unconfirmed", "invalid_pose"),
        (
            _reply(1007, 2, **{**good, "Yaw": float("nan")}),
            "unconfirmed",
            "invalid_pose",
        ),
        (_reply(1007, 2, **{**good, "PosX": True}), "unconfirmed", "invalid_pose"),
        (
            _reply(1007, 2, **{**good, "PosY": float("inf")}),
            "unconfirmed",
            "invalid_pose",
        ),
        (_reply(1007, 2, **{**good, "PosY": 10**400}), "unconfirmed", "invalid_pose"),
        (_reply(1007, 1, **good), "unconfirmed", "invalid_reply"),
        (_reply(1007, 2, **good, ErrorCode=0xE009), "rejected", None),
        (_reply(1007, 2, **good, ErrorCode=True), "unconfirmed", "invalid_reply"),
        ({"state": "disabled"}, "disabled", None),
    )
    for raw, state, reason in cases:
        native.request.return_value = raw
        result = bundle.dispatch("navigation", {"action": "pose"})
        assert (result["state"], result.get("reason")) == (state, reason)
        assert not ({"x", "y", "yaw", "PatrolDevice"} & result.keys())

    native.request.side_effect = TimeoutError()
    result = bundle.dispatch("navigation", {"action": "pose"})
    assert result["reason"] == "reply_timeout"
    assert not ({"x", "y", "yaw"} & result.keys())


def test_goal_and_localize_validate_before_writing():
    bundle, native = _card()
    for action, kwargs, error in (
        ("goal", {"x": float("nan")}, "invalid_pose"),
        ("goal", {"x": 10**400}, "invalid_pose"),
        ("localize", {"yaw": False}, "invalid_pose"),
        ("goal", {"map_id": True}, "invalid_map_id"),
        ("goal", {"map_id": -1}, "invalid_map_id"),
        ("goal", {"gait": []}, "invalid_goal_options"),
        ("goal", {"speed": True}, "invalid_goal_options"),
        ("goal", {"speed": 2}, "invalid_goal_options"),
        ("goal", {"gait": "agile_stairs"}, "invalid_goal_options"),
        ("goal", {"point_type": 2}, "invalid_goal_options"),
        ("goal", {"avoid_obstacles": "false"}, "invalid_goal_options"),
    ):
        result = bundle.dispatch(
            "navigation", {"action": action, **POSE, "confirm": True, **kwargs}
        )
        assert result["error"] == error
    native.request.assert_not_called()
    native.submit_navigation_goal.assert_not_called()


def test_goal_sends_once_and_returns_before_native_ack():
    bundle, native = _card()
    native.submit_navigation_goal.return_value = {
        "state": "submitted",
        "request_id": 11,
    }
    result = bundle.dispatch(
        "navigation", {"action": "goal", **POSE, "map_id": 7, "confirm": True}
    )
    assert (
        result["state"],
        result["request_id"],
        result["task_state"],
        result["arrival_confirmed"],
    ) == (
        "submitted",
        11,
        "unknown",
        False,
    )
    assert result["requested_target"] == {**POSE, "z": 0, "map_id": 7}
    native.submit_navigation_goal.assert_called_once_with(
        {
            "Value": 0,
            "MapID": 7,
            "PosX": 0,
            "PosY": 2,
            "PosZ": 0,
            "AngleYaw": 0,
            "PointInfo": 1,
            "Gait": 0x3002,
            "Speed": 1,
            "Manner": 0,
            "ObsMode": 0,
            "NavMode": 1,
        }
    )
    native.request.assert_not_called()

    bundle.dispatch(
        "navigation", {"action": "goal", **POSE, "autonomous": False, "confirm": True}
    )
    (items,) = native.submit_navigation_goal.call_args.args
    assert items["Speed"] == 0 and items["NavMode"] == 0


def test_status_decodes_vendor_states_and_prefers_terminal_or_failure_code():
    bundle, native = _card()
    cases = (
        (0, 0, "idle"),
        (1, 0, "leaving_dock"),
        (2, 0, "preparing"),
        (3, 0, "navigating"),
        (4, 0, "completed"),
        (5, 0, "entering_dock"),
        ("0xFF", "0", "paused"),
        (0, "8960", "completed"),
        (4, "0x2302", "cancelled"),
        (4, 0xA313, "failed"),
    )
    for status, error, expected in cases:
        native.request.return_value = _reply(
            1007, Value=0, Status=status, ErrorCode=error
        )
        result = bundle.dispatch("navigation", {"action": "status"})
        assert (result["state"], result["task_state"], result["arrival_confirmed"]) == (
            "reported",
            expected,
            False,
        )
        assert result["vendor_error_code"] is not None
        native.request.assert_called_with(1007, 1)


def test_malformed_missing_unknown_and_mismatched_replies_cannot_report_completion():
    bundle, native = _card()
    cases = (
        None,
        [],
        {"PatrolDevice": []},
        _reply(1003, Value=0, Status=4, ErrorCode=0),
        _reply(1007, Value=0, Status=4),
        _reply(1007, Value=0, Status=True, ErrorCode=0),
        _reply(1007, Value=0, Status=4, ErrorCode=False),
        _reply(1007, Status=4, ErrorCode=12),
        _reply(1007, Value=0, Status=99, ErrorCode=0),
    )
    for raw in cases:
        native.request.return_value = raw
        result = bundle.dispatch("navigation", {"action": "status"})
        assert (result["state"], result["task_state"], result["arrival_confirmed"]) == (
            "unconfirmed",
            "unknown",
            False,
        )

    for raw in (
        _reply(1003, Value=99, Status=4, ErrorCode=0),
        _reply(1003, Status=4, ErrorCode=0x2300),
    ):
        result = m20._navigation_reply("goal", raw, 0)
        assert (
            result["reason"] == "target_mismatch" and result["task_state"] == "unknown"
        )

    result = m20._navigation_reply("goal", _reply(1003, ErrorCode="0xA341"), 0)
    assert result["state"] == "rejected" and result["vendor_error_code"] == 0xA341


def test_goal_send_timeout_does_not_retry():
    bundle, native = _card()
    native.submit_navigation_goal.side_effect = TimeoutError()
    result = bundle.dispatch("navigation", {"action": "goal", **POSE, "confirm": True})
    assert (result["state"], result["reason"], result["task_state"]) == (
        "unconfirmed",
        "send_timeout",
        "unknown",
    )
    assert native.submit_navigation_goal.call_count == 1
    native.request.assert_not_called()


def test_cancel_can_send_on_same_tcp_connection_while_goal_result_is_pending():
    # The simulator keeps the goal reply pending until it sees cancel. Both
    # frames can arrive in one recv(), with the goal reply after the cancel ACK.
    def robot(listener):
        requests = []
        with listener.accept()[0] as peer:
            peer.settimeout(3)
            decoder = protocol.StreamDecoder()
            while len(requests) < 4:
                chunk = peer.recv(4096)
                assert chunk
                for message_id, packet in decoder.feed(chunk):
                    kind = packet["PatrolDevice"]["Type"]
                    requests.append(kind)
                    if kind == 1003:
                        goal_id = message_id
                        continue
                    if kind == 1004:
                        peer.sendall(
                            protocol.encode_frame(message_id, 1004, 1, {"ErrorCode": 0})
                            + protocol.encode_frame(
                                goal_id,
                                1003,
                                1,
                                {"Value": 0, "Status": 0, "ErrorCode": 0x2302},
                            )
                        )
                        continue
                    assert kind == 1007
                    code = 0x2302 if 1004 in requests else 0
                    status = 0 if code else 3
                    peer.sendall(
                        protocol.encode_frame(
                            message_id,
                            kind,
                            1,
                            {"Value": 0, "Status": status, "ErrorCode": code},
                        )
                    )
        return requests

    with socket.socket() as listener, ThreadPoolExecutor(max_workers=1) as pool:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(3)
        server = pool.submit(robot, listener)
        native = protocol.BasicServerClient(
            {
                "basic_server": {
                    "host": "127.0.0.1",
                    "tcp_port": listener.getsockname()[1],
                    "timeout": 1.5,
                }
            }
        )
        bundle, _ = _card(native)
        try:
            result = bundle.dispatch(
                "navigation", {"action": "goal", **POSE, "confirm": True}
            )
            assert result["state"] == "submitted"
            request_id = result["request_id"]
            status = bundle.dispatch("navigation", {"action": "status"})
            assert status["task_state"] == "navigating"
            assert status["last_goal"] == {
                "request_id": request_id,
                "target_value": 0,
                "reply_state": "pending",
            }

            cancel = bundle.dispatch("navigation", {"action": "cancel"})
            assert cancel["state"] == "acknowledged" and "task_state" not in cancel
            status = bundle.dispatch("navigation", {"action": "status"})
            assert status["task_state"] == "cancelled"
            receipt = status["last_goal"]
            assert receipt["request_id"] == request_id
            assert receipt["reply_state"] == "received"
            assert receipt["result"]["task_state"] == "cancelled"
            assert receipt["result"]["arrival_confirmed"] is False
            assert server.result(timeout=3) == [1003, 1007, 1004, 1007]
        finally:
            native.close()


def test_late_goal_reply_cannot_replace_newer_goal_and_disconnect_invalidates_pending_reply():
    native = protocol.BasicServerClient({})
    wire = Mock()
    native._tcp = wire
    first = native.submit_navigation_goal({"Value": 0})
    # Force the 16-bit counter to wrap to an ID that is still outstanding.
    native._message_id = (first["request_id"] - 1) & 0xFFFF
    second = native.submit_navigation_goal({"Value": 0})
    assert first["request_id"] != second["request_id"]
    wire.recv.assert_not_called()

    status_id = (second["request_id"] + 1) & 0xFFFF
    wire.recv.return_value = protocol.encode_frame(
        first["request_id"], 1003, 1, {"ErrorCode": 0x2300}
    ) + protocol.encode_frame(status_id, 1007, 1, {"Status": 3, "ErrorCode": 0})
    bundle, _ = _card(native)
    current = bundle.dispatch("navigation", {"action": "status"})
    assert current["last_goal"]["request_id"] == second["request_id"]
    assert current["last_goal"]["reply_state"] == "pending"
    wire.recv.return_value = b""
    disconnected = bundle.dispatch("navigation", {"action": "status"})
    assert disconnected["reason"] == "transport_error"
    assert disconnected["last_goal"]["reply_state"] == "connection_lost"
    wire.close.assert_called_once()


def test_cancel_rejection_localization_reply_and_disabled_transport():
    bundle, native = _card()
    native.request.return_value = _reply(1004, ErrorCode=1)
    assert bundle.dispatch("navigation", {"action": "cancel"})["state"] == "rejected"
    native.request.return_value = _reply(2101, ErrorCode=0)
    assert (
        bundle.dispatch("navigation", {"action": "localize", **POSE, "confirm": True})[
            "state"
        ]
        == "acknowledged"
    )
    native.request.assert_called_with(
        2101, 1, {"PosX": 0, "PosY": 2, "PosZ": 0, "Yaw": 0}
    )

    native.request.return_value = {"state": "disabled"}
    result = bundle.dispatch("navigation", {"action": "status"})
    assert result["state"] == "disabled" and result["task_state"] == "unknown"
    native.request.side_effect = OSError()
    assert (
        bundle.dispatch("navigation", {"action": "status"})["reason"]
        == "transport_error"
    )
