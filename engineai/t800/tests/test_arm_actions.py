"""Contract tests for the T800 drawing tool. No ROS or hardware."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm_actions import SHAPES, add_tools, request


PATH = [[0] * 6, [0, 0, 2, 0, 0, 0]]
DIAMOND = [[.1, .4], [.5, .6], [.9, .4], [.5, .2]]


def test_schema_preserves_external_confirmation_and_keeps_gear_out_of_agent_tools():
    tool = {
        "description": "", "topic_in": [{"format": "control/joint"}],
        "inputSchema": {
            "properties": {"action": {"enum": ["start", "stop", "info", "pause", "resume"]},
                           "confirm": {"type": "boolean", "default": False}},
            "x-action-params": {"pause": {"params": []}, "resume": {"params": ["confirm"]}},
            "x-hooks": {"on_interrupt_motion": {"action": "pause"}},
        },
    }
    add_tools(tool)
    assert [it["format"] for it in tool["topic_in"]] == ["control/joint", "sensor/skeleton"]
    assert tool["configSchema"]["properties"]["enable_motion"]["default"] is False
    schema = tool["inputSchema"]
    props = schema["properties"]
    assert "default" not in props["enable_motion"]
    actions = props["action"]
    assert actions["enum"][0] == "get_pose"
    assert actions["enum"][-1] == "confirm_takeover"
    assert [v["const"] for v in actions["oneOf"]] == actions["enum"]
    assert actions["oneOf"][-1]["title"] == "Confirm Takeover of Both Arms (Real Robot)"
    tools = schema["x-action-params"]
    assert {"config", "start", "confirm_takeover", "interrupt"}.isdisjoint(tools)
    assert "enable_motion" not in {p for t in tools.values() for p in t["params"]}
    assert props["confirm"]["default"] is False and tools["resume"]["params"] == ["confirm"]
    assert tools["get_pose"]["readOnly"] and tools["follow_path"]["required"] == ["points_cm"]
    assert schema["x-completion"] == {"actions": ["draw", "follow_path"], "timeout": 120}
    assert schema["x-hooks"]["on_interrupt_all"] == {"action": "interrupt"}
    assert schema["x-hooks"]["on_interrupt_motion"] == {"action": "pause"}
    for hand, default in (("left", "circle"), ("right", "square")):
        assert props[hand]["enum"][0] == props[hand]["default"] == default
        assert set(props[hand]["enum"]) == set(SHAPES)
        assert {hand, hand + "_outline", hand + "_size_cm"} <= set(tools["draw"]["params"])
    assert props["size_cm"]["maximum"] == 30
    speed = props["speed_scale"]
    assert speed["type"] == "number" and "enum" not in speed and "multipleOf" not in speed
    assert (speed["minimum"], speed["default"], speed["maximum"]) == (.5, 1., 4.)
    for action in ("draw", "follow_path"):
        assert {"speed_scale", "laps", "preview"} <= set(tools[action]["params"]) <= props.keys()
        assert "speed_limited" in tools[action]["description"]
        assert "planned_speed_scale" in tools[action]["description"]
    json.dumps(tool, allow_nan=False)


def test_defaults_and_per_arm_overrides():
    spec = request("draw", {})
    assert spec.names == ("circle", "square") and spec.sizes_cm == (8, 8)
    assert spec.cyclic and spec.origin == "ready" and spec.points is None
    assert spec.laps == 3 and spec.speed_scale == 1
    one = request("draw", dict(left="hold", right="heart", size_cm=2, right_size_cm=30, laps=5, speed_scale=2))
    assert one.names == ("hold", "heart") and one.sizes_cm == (2, 30)
    assert one.laps == 5 and one.speed_scale == 2


def test_custom_outlines_fit_long_side_preserving_order_aspect_and_input():
    closed = DIAMOND + DIAMOND[:1]
    spec = request("draw", dict(left="custom", left_outline=closed, right="custom",
                                right_outline=json.dumps(DIAMOND), left_size_cm=16, speed_scale=.5))
    assert spec.sizes_cm == (16, 8)
    for outline in spec.outlines:
        np.testing.assert_allclose(outline, [[0, .25], [.5, .5], [1, .25], [.5, 0]])
    assert closed[0] == [.1, .4] and len(closed) == 5


def test_path_converts_six_offsets_to_two_wrists_in_metres_without_accumulating():
    points = PATH + [[-1., 2., 3., 4., 5., 6.]]
    spec = request("follow_path", {"points_cm": json.dumps(points)})
    assert spec.points.shape == (3, 2, 3)
    np.testing.assert_allclose(spec.points[-1], [[-.01, .02, .03], [.04, .05, .06]])
    assert spec.origin == "current" and not spec.cyclic and spec.laps == 1
    cycle = request("follow_path", dict(points_cm=points + [[0] * 6], origin="ready", laps=4))
    assert cycle.origin == "ready" and cycle.cyclic and cycle.laps == 4
    np.testing.assert_array_equal(cycle.points[[0, -1]], np.zeros((2, 2, 3)))


def test_canvas_hidden_fields_do_not_change_gear_or_leak_into_agent_actions():
    fields = dict(_tool_name="arm_servo", instance_id="card", input_topic="/ik", confirm=False,
                  points_cm=PATH, origin="current", left="figure8", preview=True)
    assert request("draw", fields).names == ("figure8", "square")
    assert request("follow_path", fields).origin == "current"
    for action in ("draw", "follow_path"):
        for extra in (dict(_trace_id="agent"), dict(enable_motion=True), dict(confirm=True)):
            with pytest.raises(ValueError, match="unexpected"):
                request(action, {**fields, **extra})


@pytest.mark.parametrize("scale", [.5, 1.25, 2.01, 3.5, 4., 4])
def test_continuous_speed_requests_reach_the_planner_unchanged(scale):
    assert request("draw", {"speed_scale": scale}).speed_scale == scale
    assert request("follow_path", {"points_cm": PATH, "speed_scale": scale}).speed_scale == scale


@pytest.mark.parametrize("bad", [
    {"laps": True}, {"laps": 0}, {"laps": 6}, {"laps": 2.5}, {"preview": "false"},
    {"speed_scale": True}, {"speed_scale": "1"}, {"speed_scale": float("nan")},
    {"speed_scale": .49}, {"speed_scale": 4.01}, {"speed_scale": float("inf")},
    {"_trace_id": "agent", "enable_motion": True}, {"confirm": True}, {"poses": PATH},
])
def test_bad_controls_reject_both_actions(bad):
    with pytest.raises(ValueError):
        request("draw", bad)
    with pytest.raises(ValueError):
        request("follow_path", dict(points_cm=PATH, **bad))


@pytest.mark.parametrize("bad", [
    {"left": "hold", "right": "hold"}, {"left": "hexagon"}, {"left_outline": DIAMOND},
    {"right_size_cm": True}, {"left_size_cm": 1.99}, {"size_cm": 30.01},
    {"size_cm": float("nan")}, {"size_cm": "20"}, {"origin": "current"},
])
def test_bad_drawing_rejects_the_pair(bad):
    with pytest.raises(ValueError):
        request("draw", bad)


@pytest.mark.parametrize("outline", [
    None, [], "broken", " " * 4097, json.dumps(json.dumps(DIAMOND)), DIAMOND * 5,
    [[0, 0], [.5, .5], [1, 1]], [[0, 0], [1, 1], [0, 0]], DIAMOND + [DIAMOND[-1]],
    DIAMOND + [[True, 0]], DIAMOND + [[.1, float("nan")]], DIAMOND + [[1, -.3]],
])
def test_invalid_custom_outline(outline):
    with pytest.raises(ValueError):
        request("draw", dict(right="custom", right_outline=outline))


@pytest.mark.parametrize("args", [
    {}, {"points_cm": PATH, "laps": 2}, {"points_cm": PATH, "origin": "invalid"},
    {"points_cm": [0] * 6}, {"points_cm": [[0] * 6, [0] * 5]},
    {"points_cm": [[0] * 6, [True] * 6]}, {"points_cm": [[0] * 6, [11] * 6]},
    {"points_cm": [[0] * 6] * 2}, {"points_cm": [[1] * 6, [0] * 6]},
    {"points_cm": [[0] * 6] + [[15 * (-1)**i, 0, 0, 0, 0, 0] for i in range(6)]},
])
def test_invalid_or_excessive_path(args):
    with pytest.raises(ValueError):
        request("follow_path", args)
