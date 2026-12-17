"""M20 Pro navigation card tests with synthetic vendor replies."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock, call

from test_lynx_m20_driver import m20

POSE = {"x": 0, "y": 2, "yaw": 0}


def _reply(request_type, **items):
    return {"PatrolDevice": {"Type": request_type, "Command": 1, "Items": items}}


def _card():
    from common.vendor_runtime import DriverBundle

    native = Mock()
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
    assert actions["status"]["readOnly"] is True
    assert actions["status"]["params"] == actions["cancel"]["params"] == []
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


def test_goal_preserves_map_pose_and_reports_result_without_physical_confirmation():
    bundle, native = _card()
    raw = _reply(1003, Value=0, Status=4, ErrorCode="0x2300")
    native.request.return_value = raw
    result = bundle.dispatch(
        "navigation", {"action": "goal", **POSE, "map_id": 7, "confirm": True}
    )
    assert (result["state"], result["task_state"], result["arrival_confirmed"]) == (
        "reported",
        "completed",
        False,
    )
    assert result["requested_target"] == {**POSE, "z": 0, "map_id": 7}
    assert result["target_value"] == 0
    assert result["PatrolDevice"] == raw["PatrolDevice"]
    native.request.assert_called_once_with(
        1003,
        1,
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
        },
    )

    native.request.return_value = _reply(1003, ErrorCode=0)
    ack = bundle.dispatch(
        "navigation", {"action": "goal", **POSE, "autonomous": False, "confirm": True}
    )
    assert ack["state"] == "acknowledged"
    assert ack["task_state"] == "unknown" and not ack["arrival_confirmed"]
    assert native.request.call_args.args[2]["Speed"] == 0
    assert native.request.call_args.args[2]["NavMode"] == 0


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

    native.request.return_value = _reply(1003, Value=99, Status=4, ErrorCode=0)
    result = bundle.dispatch("navigation", {"action": "goal", **POSE, "confirm": True})
    assert result["reason"] == "target_mismatch" and result["task_state"] == "unknown"
    native.request.return_value = _reply(1003, Status=4, ErrorCode=0x2300)
    result = bundle.dispatch("navigation", {"action": "goal", **POSE, "confirm": True})
    assert result["state"] == "unconfirmed" and result["reason"] == "target_mismatch"

    native.request.return_value = _reply(1003, ErrorCode="0xA341")
    result = bundle.dispatch("navigation", {"action": "goal", **POSE, "confirm": True})
    assert result["state"] == "rejected" and result["vendor_error_code"] == 0xA341


def test_timed_out_goal_is_not_retried_and_status_and_cancel_are_independent():
    bundle, native = _card()
    native.request.side_effect = [
        TimeoutError(),
        _reply(1007, Value=0, Status=3, ErrorCode=0),
        _reply(1004, ErrorCode=0),
        _reply(1007, Value=0, Status=0, ErrorCode=0x2302),
    ]
    goal = bundle.dispatch("navigation", {"action": "goal", **POSE, "confirm": True})
    assert (goal["state"], goal["reason"], goal["task_state"]) == (
        "unconfirmed",
        "reply_timeout",
        "unknown",
    )
    assert native.request.call_count == 1
    assert (
        bundle.dispatch("navigation", {"action": "status"})["task_state"]
        == "navigating"
    )
    cancel = bundle.dispatch("navigation", {"action": "cancel"})
    assert cancel["state"] == "acknowledged" and "task_state" not in cancel
    assert (
        bundle.dispatch("navigation", {"action": "status"})["task_state"] == "cancelled"
    )
    assert native.request.call_args_list[1:] == [
        call(1007, 1),
        call(1004, 1),
        call(1007, 1),
    ]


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
