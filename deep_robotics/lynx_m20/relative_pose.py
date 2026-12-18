"""山猫 M20 Pro 平面相对位姿与 basic_server 地图任务点。"""

import math


# 原厂坐标字段为 float。先比较范围再转型，避免 JSON 超大整数溢出。
_FLOAT_MAX = float.fromhex("0x1.fffffep+127")


def _number(value, field):
    if type(value) not in (int, float) or not -_FLOAT_MAX <= value <= _FLOAT_MAX:
        raise ValueError(f"{field} 必须是原厂浮点范围内的有限数字")
    return float(value)


def _offset(x, y, yaw):
    x = _number(x, "x_m")
    y = _number(y, "y_m")
    yaw = _number(yaw, "yaw_deg")
    if math.hypot(x, y) > 3:
        raise ValueError("相对位移的水平距离不能超过 3 米")
    if abs(yaw) > 180:
        raise ValueError("yaw_deg 必须在 [-180, 180] 度内")
    return x, y, yaw


def parse_offset(args):
    """起点前方和左方为正，偏航增量向左为正。"""
    if not isinstance(args, dict):
        raise ValueError("相对位姿参数必须是对象")
    return _offset(args.get("x_m", 0), args.get("y_m", 0), args.get("yaw_deg", 0))


def parse_pose(items):
    """解析 1007/2 的 Items。Location=0 表示定位正常。"""
    if not isinstance(items, dict):
        raise ValueError("缺少有效的定位 Items")
    code = items.get("ErrorCode", 0)
    if type(code) is not int or code != 0:
        raise ValueError("定位查询返回异常 ErrorCode")
    if type(items.get("Location")) is not int or items["Location"] != 0:
        raise ValueError("定位丢失或 Location 未知")
    return {
        "x_m": _number(items.get("PosX"), "PosX"),
        "y_m": _number(items.get("PosY"), "PosY"),
        "z_m": _number(items.get("PosZ"), "PosZ"),
        "yaw_rad": _number(items.get("Yaw"), "Yaw"),
    }


def _components(pose):
    if not isinstance(pose, dict):
        raise ValueError("地图位姿必须是对象")
    return tuple(_number(pose.get(k), k) for k in ("x_m", "y_m", "z_m", "yaw_rad"))


def target_pose(start, offset):
    """位移和偏航都以同一个起始姿态为基准，目标高度不变。"""
    x, y, z, yaw = _components(start)
    if not isinstance(offset, (tuple, list)) or len(offset) != 3:
        raise ValueError("相对位姿必须包含 x_m、y_m、yaw_deg")
    forward, left, turn = _offset(*offset)
    c, s = math.cos(yaw), math.sin(yaw)
    dx = forward * c - left * s
    dy = forward * s + left * c
    return {
        "x_m": x + dx,
        "y_m": y + dy,
        "z_m": z,
        "yaw_rad": math.remainder(yaw + math.radians(turn), math.tau),
    }


def pose_error(actual, target):
    """计算水平距离和无符号最短偏航误差，角误差以度返回。"""
    x, y, _, yaw = _components(actual)
    tx, ty, _, tyaw = _components(target)
    distance = _number(math.hypot(tx - x, ty - y), "distance_m")
    delta = _number(tyaw - yaw, "yaw_delta")
    return {
        "distance_m": distance,
        "yaw_error_deg": abs(math.degrees(math.remainder(delta, math.tau))),
    }


def goal_items(target):
    """1003/1 任务点，固定平地、低速、前进、自主导航和避障。"""
    x, y, z, yaw = _components(target)
    return {
        "Value": 0, "MapID": 0, "PosX": x, "PosY": y, "PosZ": z,
        "AngleYaw": math.remainder(yaw, math.tau), "PointInfo": 1,
        "Gait": 0x3002, "Speed": 1, "Manner": 0, "ObsMode": 0, "NavMode": 1,
    }
