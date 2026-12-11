"""山猫 M20 IMU 卡纯函数层。

职责：把 ``sensor_msgs/msg/Imu`` 转成 ``data/json`` 渲染器可直接显示的
**顶层标量**（bumi 交接 §6：嵌套对象会被当成原始 JSON 文本显示）。
本模块不 import rclpy、不发命令，可在开发机直接单测。

字段来源：config.yaml ``topics.imu``（默认 ``/IMU``），由 M20Nodes 订阅。
"""

from __future__ import annotations


def _field(source, name, default=None):
    """同时兼容 ROS 消息对象与 jsonable() 产出的 dict。"""
    if source is None:
        return default
    if isinstance(source, dict):
        return source.get(name, default)
    return getattr(source, name, default)


def _number(value):
    """只接受有限实数；NaN / 字符串 / None 一律 None，与 bumi 三态一致。"""
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if number != number or number in (float("inf"), float("-inf")):
        return None
    return number


def _axis(source, *names):
    values = [_number(_field(source, name)) for name in names]
    return values if all(value is not None for value in values) else []


def _group_unavailable(message, group) -> bool:
    """``sensor_msgs/Imu`` 用该组协方差首元素为负表示「这组没测」。

    协议只定义了 ``-1``，这里按符号判：仓库里 ``agibot/A3`` 也是 ``< 0``，有些
    固件会填别的负值。关键在于**有固件在标记不可用的同时仍然塞一个单位四元数**，
    直接下发会让下游把「没测到的姿态」画成机器人笔直站立。
    """
    covariance = _field(message, f"{group}_covariance")
    if covariance is None:
        return False
    try:
        first = _number(covariance[0])
    except (TypeError, IndexError, KeyError):
        return False
    return first is not None and first < 0


def flatten_imu(message) -> dict:
    """把一条 Imu 消息扁平成全标量 payload。

    四元数与三轴量拆成 ``quat_w`` / ``gyro_x`` 等独立字段；任一分量为
    None 时该组向量字段输出 None（不输出部分向量，避免画出错误姿态）。
    某组协方差标了不可用时，该组整体置 None —— 单位四元数是占位值，不是测量值。
    协方差矩阵本身不发布（渲染器用不上，且会让 payload 变成嵌套结构）。
    """
    orientation = _field(message, "orientation")
    angular = _field(message, "angular_velocity")
    linear = _field(message, "linear_acceleration")

    quaternion = [] if _group_unavailable(message, "orientation") else _axis(orientation, "w", "x", "y", "z")
    gyroscope = [] if _group_unavailable(message, "angular_velocity") else _axis(angular, "x", "y", "z")
    accelerometer = [] if _group_unavailable(message, "linear_acceleration") else _axis(linear, "x", "y", "z")

    header = _field(message, "header")
    stamp = _field(header, "stamp")
    sec = _number(_field(stamp, "sec")) if stamp is not None else None
    nanosec = _number(_field(stamp, "nanosec")) if stamp is not None else None
    frame_id = _field(header, "frame_id", "") or ""

    payload = {
        "quat_w": quaternion[0] if quaternion else None,
        "quat_x": quaternion[1] if quaternion else None,
        "quat_y": quaternion[2] if quaternion else None,
        "quat_z": quaternion[3] if quaternion else None,
        "gyro_x": gyroscope[0] if gyroscope else None,
        "gyro_y": gyroscope[1] if gyroscope else None,
        "gyro_z": gyroscope[2] if gyroscope else None,
        "acc_x": accelerometer[0] if accelerometer else None,
        "acc_y": accelerometer[1] if accelerometer else None,
        "acc_z": accelerometer[2] if accelerometer else None,
        "stamp_sec": sec,
        "stamp_nanosec": nanosec,
        "frame_id": str(frame_id),
    }
    # 这条样本是否至少有一组可信数据：直接下发，免得每个消费端各自重算一遍
    # 「四元数齐不齐 / 两路三轴齐不齐」。注意 `usable=true` 不代表姿态可用——
    # 姿态要看 `quat_*` 是否为 null（协方差标了不可用时这里就是 null）。
    payload["usable"] = imu_is_usable(payload)
    return payload


def imu_is_usable(payload: dict) -> bool:
    """四元数或角速度/线加速度至少一组有效，才算这条 IMU 样本有可用数据。

    姿态是否可用单独看 ``quat_w``..``quat_z``：厂商可以在协方差里声明「姿态没测」
    同时仍然给出单位四元数，那种占位值已经被置 None，不会走到这里。
    """
    if not isinstance(payload, dict):
        return False
    quaternion = all(payload.get(f"quat_{axis}") is not None for axis in "wxyz")
    gyroscope = all(payload.get(f"gyro_{axis}") is not None for axis in "xyz")
    accelerometer = all(payload.get(f"acc_{axis}") is not None for axis in "xyz")
    return quaternion or (gyroscope and accelerometer)
