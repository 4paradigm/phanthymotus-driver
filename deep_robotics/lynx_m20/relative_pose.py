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


def _validate_reply(items):
    if not isinstance(items, dict):
        raise ValueError("缺少有效的定位 Items")
    code = items.get("ErrorCode", 0)
    if type(code) is not int:
        raise ValueError("定位查询 ErrorCode 格式无效")
    if code:
        raise ValueError(f"原厂定位查询异常 0x{code:04X}")


def require_localized(items):
    _validate_reply(items)
    if "Location" not in items:
        raise ValueError("缺少 Location，无法确认定位")
    location = items["Location"]
    if type(location) is not int:
        raise ValueError(f"Location 格式无效（{type(location).__name__}），需要整数 0")
    if location == 1:
        raise ValueError("Location=1 定位丢失，停稳并结束导航后核对地图与实际位姿")
    if location != 0:
        raise ValueError(f"Location={location} 未知，请核对定位服务和固件")


def parse_pose(items, *, query_location=None):
    """1007/2 若只给完整位姿，另查一次 2002/1。绝不替换已有的 Location。"""
    _validate_reply(items)
    split = "Location" not in items and query_location is not None
    if not split:
        require_localized(items)
    missing = [k for k in ("PosX", "PosY", "PosZ", "Yaw") if k not in items]
    if missing:
        fields = (["Location"] if split else []) + missing
        raise ValueError(f"1007/2 缺少 {', '.join(fields)}，请核对定位服务和固件")
    pose = {
        "x_m": _number(items["PosX"], "PosX"),
        "y_m": _number(items["PosY"], "PosY"),
        "z_m": _number(items["PosZ"], "PosZ"),
        "yaw_rad": _number(items["Yaw"], "Yaw"),
    }
    if split:
        try:
            status = query_location()
            require_localized(status)
        except (OSError, ValueError) as exc:
            raise ValueError(f"1007/2 缺少 Location，2002/1 {exc}") from exc
    return pose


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


def parse_ros_odom(msg):
    """解析 /ODOM 的地图位姿和纳秒时间戳。调用方检查时效及帧间递增。"""
    try:
        header = msg["header"]
        if header["frame_id"] != "map" or msg["child_frame_id"] not in ("", "base_link"):
            raise ValueError("/ODOM 坐标系不符，要求 map，子坐标系为空或 base_link")
        stamp = header["stamp"]
        sec, nsec = stamp["sec"], stamp["nanosec"]
        pose = msg["pose"]["pose"]
        position, orientation = pose["position"], pose["orientation"]
        x, y, z = (_number(position[k], f"/ODOM position.{k}") for k in "xyz")
        qx, qy, qz, qw = (_number(orientation[k], f"/ODOM orientation.{k}") for k in "xyzw")
    except (KeyError, TypeError) as exc:
        raise ValueError("/ODOM 缺少有效的坐标系、stamp 或位姿字段") from exc
    if (type(sec) is not int or not 0 <= sec < 2**31 or type(nsec) is not int
            or not 0 <= nsec < 10**9 or sec == nsec == 0):
        raise ValueError("/ODOM header.stamp 无效")

    norm = math.hypot(qx, qy, qz, qw)
    if abs(norm - 1) > 1e-3:
        raise ValueError("/ODOM 姿态四元数未归一化")
    # 取机身前轴在地图水平面的投影，保留俯仰和横滚对偏航的影响。
    forward_x = qw * qw + qx * qx - qy * qy - qz * qz
    forward_y = 2 * (qx * qy + qw * qz)
    if math.hypot(forward_x, forward_y) < 1e-6:
        raise ValueError("/ODOM 无法确定水平朝向")
    return {"x_m": x, "y_m": y, "z_m": z, "yaw_rad": math.atan2(forward_y, forward_x)}, sec * 10**9 + nsec


def ros_velocity(actual, target, *, position_tolerance, yaw_tolerance_deg):
    """按当前位姿计算一帧 /NAV_CMD，先平移后转向。比例增益均为 1/s。"""
    position_tolerance = _number(position_tolerance, "position_tolerance")
    yaw_tolerance_deg = _number(yaw_tolerance_deg, "yaw_tolerance_deg")
    if position_tolerance < 0 or yaw_tolerance_deg < 0:
        raise ValueError("位置和朝向容差不能为负")
    x, y, _, yaw = _components(actual)
    tx, ty, _, tyaw = _components(target)
    dx, dy = tx - x, ty - y
    distance = _number(math.hypot(dx, dy), "distance_m")
    delta = math.remainder(_number(tyaw - yaw, "yaw_delta"), math.tau)
    # 预留 float32 舍入误差，确保序列化后仍不超过 0.10 m/s 和 0.20 rad/s。
    linear_limit, angular_limit = 0.09999999, 0.19999998
    if distance > position_tolerance:
        scale = min(1., linear_limit / distance)
        c, s = math.cos(yaw), math.sin(yaw)
        return scale * (c * dx + s * dy), scale * (-s * dx + c * dy), 0.
    if abs(delta) > math.radians(yaw_tolerance_deg):
        return 0., 0., max(-angular_limit, min(angular_limit, delta))
    return 0., 0., 0.
