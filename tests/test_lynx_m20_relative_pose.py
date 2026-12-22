"""山猫相对移动卡的起始机体系与原生导航字段，不连接设备。"""

import math

import pytest

from deep_robotics.lynx_m20.relative_pose import (
    goal_items,
    parse_offset,
    parse_pose,
    parse_ros_odom,
    pose_error,
    ros_velocity,
    target_pose,
)


ITEMS = {"Location": 0, "PosX": 4, "PosY": -3, "PosZ": 0.25, "Yaw": math.pi / 2}
POSE = {"x_m": 4, "y_m": -3, "z_m": 0.25, "yaw_rad": math.pi / 2}


def test_start_frame_rotation_translation_and_final_heading():
    # 起点朝北，前进两米、向左一米的目标在西北方，最终右转 90° 朝东。
    start = parse_pose(ITEMS)
    assert start == POSE
    offset = parse_offset({"x_m": 2, "y_m": 1, "yaw_deg": -90})
    target = target_pose(start, offset)
    assert target == pytest.approx({"x_m": 3, "y_m": -1, "z_m": 0.25, "yaw_rad": 0})
    assert start == POSE
    assert goal_items(target) == pytest.approx({
        "Value": 0, "MapID": 0, "PosX": 3, "PosY": -1, "PosZ": 0.25,
        "AngleYaw": 0, "PointInfo": 1, "Gait": 0x3002,
        "Speed": 1, "Manner": 0, "ObsMode": 0, "NavMode": 1,
    })


def test_negative_offsets_do_not_change_final_heading_or_select_reverse_mode():
    target = target_pose(POSE, parse_offset({"x_m": -1, "y_m": -2}))
    assert target == pytest.approx(dict(POSE, x_m=6, y_m=-4))
    assert goal_items(target)["AngleYaw"] == pytest.approx(math.pi / 2)
    assert goal_items(target)["Manner"] == 0


@pytest.mark.parametrize("initial,turn,final", [(170, 25, -165), (-170, -30, 160)])
def test_turn_in_place_across_wrap(initial, turn, final):
    start = dict(POSE, yaw_rad=math.radians(initial))
    target = target_pose(start, parse_offset({"yaw_deg": turn}))
    assert target == pytest.approx(dict(POSE, yaw_rad=math.radians(final)))
    assert goal_items(target)["AngleYaw"] == pytest.approx(math.radians(final))


def test_horizontal_distance_and_unsigned_shortest_angle_are_independent():
    a = dict(POSE, yaw_rad=math.radians(179))
    b = dict(POSE, x_m=4.03, y_m=-2.96, z_m=0.27, yaw_rad=math.radians(-179))
    expected = {"distance_m": 0.05, "yaw_error_deg": 2}
    assert pose_error(a, b) == pytest.approx(expected)
    assert pose_error(b, a) == pytest.approx(expected)
    assert pose_error(POSE, dict(POSE, yaw_rad=-math.pi / 2))["yaw_error_deg"] == 180


def test_zero_and_inclusive_limits():
    assert parse_pose(dict(ITEMS, ErrorCode=0)) == POSE
    assert target_pose(POSE, parse_offset({})) == POSE
    assert parse_offset({"y_m": -3, "yaw_deg": 180}) == (0, -3, 180)
    assert parse_offset({"x_m": 1.8, "y_m": 2.4, "yaw_deg": -180}) == (1.8, 2.4, -180)


@pytest.mark.parametrize("args", [
    {"x_m": 2.5, "y_m": 2}, {"x_m": -3.00001}, {"yaw_deg": 180.01}, {"yaw_deg": -181},
])
def test_offset_rejects_out_of_bounds_both_before_and_during_transform(args):
    with pytest.raises(ValueError):
        parse_offset(args)
    with pytest.raises(ValueError):
        target_pose(POSE, (args.get("x_m", 0), args.get("y_m", 0), args.get("yaw_deg", 0)))


@pytest.mark.parametrize("invalid", [
    True, False, None, "0", [], math.inf, -math.inf, math.nan, 1e39, 10**400,
])
def test_non_numeric_or_unrepresentable_values_never_reach_the_goal(invalid):
    for key in ("x_m", "y_m", "yaw_deg"):
        with pytest.raises(ValueError):
            parse_offset({key: invalid})
    for key in ("PosX", "PosY", "PosZ", "Yaw"):
        with pytest.raises(ValueError):
            parse_pose({**ITEMS, key: invalid})
    for key in POSE:
        with pytest.raises(ValueError):
            goal_items({**POSE, key: invalid})


def test_missing_or_unhealthy_pose_cannot_be_assumed_valid():
    for key in ITEMS:
        with pytest.raises(ValueError):
            parse_pose({k: v for k, v in ITEMS.items() if k != key})
    for key in ("ErrorCode", "Location"):
        for invalid in (False, "0", None, 0.0, 1, -1):
            with pytest.raises(ValueError):
                parse_pose({**ITEMS, key: invalid})


def test_invalid_objects_and_overflow_report_value_errors():
    for function in (parse_pose, parse_offset, goal_items):
        with pytest.raises(ValueError):
            function(None)
    with pytest.raises(ValueError):
        target_pose(POSE, (1, 2))
    with pytest.raises(ValueError):
        pose_error(dict(POSE, x_m=3e38), dict(POSE, x_m=-3e38))


def odom():
    return {
        "header": {"frame_id": "map", "stamp": {"sec": 1_700_000_000, "nanosec": 15}},
        "child_frame_id": "",
        "pose": {"pose": {"position": {"x": 4, "y": -3, "z": .25},
                          "orientation": {"x": 0, "y": 0, "z": math.sqrt(.5), "w": math.sqrt(.5)}}},
    }


@pytest.mark.parametrize("child", ["", "base_link"])
def test_ros_odom_map_heading_and_integer_timestamp(child):
    msg = odom()
    msg["child_frame_id"] = child
    pose, stamp_ns = parse_ros_odom(msg)
    assert pose == pytest.approx(POSE)
    assert type(stamp_ns) is int and stamp_ns == 1_700_000_000_000_000_015
    msg["header"]["stamp"]["nanosec"] += 1
    assert parse_ros_odom(msg)[1] == stamp_ns + 1


@pytest.mark.parametrize("sec,nsec", [(None, 0), (1, False), (True, 1), ("1", 2), (1., 2), (1, 2.),
                                      (-1, 0), (0, 0), (1, -1), (1, 10**9), (2**31, 1)])
def test_ros_odom_rejects_bad_stamp(sec, nsec):
    msg = odom()
    msg["header"]["stamp"] = {"sec": sec, "nanosec": nsec}
    with pytest.raises(ValueError, match="stamp"):
        parse_ros_odom(msg)


@pytest.mark.parametrize("path,value", [
    ("header", False), ("header.frame_id", "odom"), ("child_frame_id", "lidar"),
    ("pose", []), ("pose.pose.position", None), ("pose.pose.position.x", "1"),
    ("pose.pose.position.y", math.nan), ("pose.pose.position.z", False),
    ("pose.pose.orientation.w", math.inf), ("pose.pose.orientation.z", 0),
    ("pose.pose.orientation", dict(x=0, y=0, z=0, w=0)),
    ("pose.pose.orientation", dict(x=0, y=math.sqrt(.5), z=0, w=math.sqrt(.5))),
])
def test_ros_odom_fails_closed_on_wrong_frame_invalid_or_missing_fields(path, value):
    msg = odom()
    node = msg
    *keys, leaf = path.split(".")
    for key in keys:
        node = node[key]
    node[leaf] = value
    with pytest.raises(ValueError):
        parse_ros_odom(msg)
    del node[leaf]
    with pytest.raises(ValueError):
        parse_ros_odom(msg)


TOL = {"position_tolerance": .01, "yaw_tolerance_deg": 1.0}


@pytest.mark.parametrize("offset,expected", [
    ((-.1, 0, 0), (-.1, 0, 0)), ((0, .05, 90), (0, .05, 0)), ((0, -.03, 45), (0, -.03, 0)),
    ((1.8, 2.4, -90), (.06, .08, 0)),
])
def test_ros_velocity_in_body_frame_and_translation_first(offset, expected):
    start, _ = parse_ros_odom(odom())
    target = target_pose(start, offset)
    velocity = ros_velocity(start, target, **TOL)
    assert velocity == pytest.approx(expected)
    assert all(type(v) is float for v in velocity)
    assert math.hypot(*velocity[:2]) <= .1
    assert ros_velocity(target, target, **TOL) == (0., 0., 0.)


def test_ros_velocity_uses_current_heading_and_inclusive_tolerances():
    actual = dict(POSE, x_m=0., y_m=0., yaw_rad=0.)
    goal = dict(actual, x_m=.01, yaw_rad=math.radians(1))
    assert ros_velocity(actual, goal, **TOL) == (0., 0., 0.)
    goal.update(x_m=.025, yaw_rad=math.pi)
    assert ros_velocity(actual, goal, **TOL) == pytest.approx((.025, 0., 0.))
    actual["yaw_rad"] = math.pi / 2
    assert ros_velocity(actual, goal, **TOL) == pytest.approx((0., -.025, 0.))


@pytest.mark.parametrize("current,goal,turn", [(179, -179, math.radians(2)), (-179, 179, math.radians(-2)),
                                               (0, 90, .2), (0, -90, -.2)])
def test_ros_velocity_turns_by_shortest_arc_with_yaw_limit(current, goal, turn):
    actual = dict(POSE, yaw_rad=math.radians(current))
    target = dict(POSE, yaw_rad=math.radians(goal))
    command = ros_velocity(actual, target, **TOL)
    assert command == pytest.approx((0., 0., turn))
    assert abs(command[2]) <= .2


@pytest.mark.parametrize("bad", [None, True, "0", math.inf, math.nan, -1])
def test_ros_velocity_rejects_bad_tolerances(bad):
    for key in TOL:
        with pytest.raises(ValueError):
            ros_velocity(POSE, POSE, **{**TOL, key: bad})
