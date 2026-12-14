"""山猫 M20 关节卡纯函数层。

职责：把 ``drdds/msg/JointsData``（16 关节）扁平成 ``data/json`` 渲染器
可直接显示的**顶层标量**。字段名依据仓库固定的 deep-robotics-msg 归档：
JointsData { header, data: JointsDataValue { joints_data: JointData[16] } }，
JointData { name, data_id, status_word, position, torque, velocity,
motion_temp, driver_temp }。本模块不 import rclpy。
"""

from __future__ import annotations


JOINT_COUNT = 16


def _field(source, name, default=None):
    if source is None:
        return default
    if isinstance(source, dict):
        return source.get(name, default)
    return getattr(source, name, default)


def _number(value):
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if number != number or number in (float("inf"), float("-inf")):
        return None
    return number


def _joint_records(message):
    data = _field(message, "data")
    records = _field(data, "joints_data")
    if records is None:
        # jsonable() may have already turned the nested message into a dict.
        records = _field(message, "joints_data")
    if not isinstance(records, (list, tuple)):
        return []
    # 这里**不截断**：条数本身是诊断信息，截掉之后 17 条会被报成 16 条并判 ready。
    # 超出 JOINT_COUNT 的部分不生成 joint_XX_* 字段（schema 固定 16 槽），
    # 但要在 joint_count / extra_joints 里如实计数。
    return list(records)


def flatten_joints(message, *, expected_count: int = JOINT_COUNT) -> dict:
    """把 JointsData 扁平成 ``joint_00_*`` 形式的全标量 payload。

    ``joint_count`` = **实际收到**条数（可能大于 16，不截断）；``extra_joints``
    = 超出 16 槽、因此没有生成字段的条数；``usable_joints`` = 位置/速度/力矩
    三项都有效的条数。真实关节数不足、超出或全是空记录时都不伪造数值，
    ``ready`` 为 False 并保留收到的原始条数，供真机核对。

    消费端按 ``min(joint_count, 16)`` 遍历 ``joint_XX_*``：多出来的关节只计数、
    不出字段，避免把一条 17 关节的消息当成 16 关节的合法样本。
    """
    records = _joint_records(message)
    received = len(records)
    payload = {
        "joint_count": received,
        "extra_joints": max(0, received - JOINT_COUNT),
        "ready": False,
    }
    # 固定 16 槽：先把每个槽都铺成 null 再覆盖收到的记录。只给「收到的那几条」出
    # 字段看着更干净，但短样本与首帧就会缺键——消费端按 16 槽渲染时看到的是
    # 「属性不存在」而不是「读到 null」，两者在渲染器里是两回事，也和本文档
    # 承诺的「缺失字段为 null」不符。
    fields = ("name", "position", "velocity", "torque", "motion_temp", "driver_temp")
    for index in range(JOINT_COUNT):
        prefix = f"joint_{index:02d}"
        for field in fields:
            payload[f"{prefix}_{field}"] = None
    usable = 0
    for index, record in enumerate(records[:JOINT_COUNT]):
        name = _field(record, "name", "")
        position = _number(_field(record, "position"))
        velocity = _number(_field(record, "velocity"))
        torque = _number(_field(record, "torque"))
        motion_temp = _number(_field(record, "motion_temp"))
        driver_temp = _number(_field(record, "driver_temp"))
        prefix = f"joint_{index:02d}"
        payload[f"{prefix}_name"] = str(name or "")
        payload[f"{prefix}_position"] = position
        payload[f"{prefix}_velocity"] = velocity
        payload[f"{prefix}_torque"] = torque
        payload[f"{prefix}_motion_temp"] = motion_temp
        payload[f"{prefix}_driver_temp"] = driver_temp
        if position is not None and velocity is not None and torque is not None:
            usable += 1
    payload["usable_joints"] = usable
    # 条数与期望值必须严格相等：收到的比期望多同样算不 ready，否则 17 条里
    # 前 16 条都有效就会被判成「16 关节全部就绪」，把不一致藏起来。
    payload["ready"] = received == expected_count and usable == expected_count
    return payload


def validate_expected_count(value) -> int:
    """区间校验写在 __init__ 调用的纯函数里，越界抛 ValueError，不 clamp。"""
    if isinstance(value, bool):
        raise ValueError("expected_joints must be an integer")
    # 15.9 被 int() 静默截成 15 会让「期望 16 关节」在真机上悄悄变成 15，
    # 所以非整数浮点必须先拒绝，而不是截断后再校验区间。
    if isinstance(value, float):
        if not value.is_integer():
            raise ValueError(f"expected_joints must be a whole number, got {value!r}")
        count = int(value)
    elif isinstance(value, int):
        count = value
    else:
        # "15" / b"15" 这类带引号的配置值 int() 也能吃下去，但那不是整数配置，
        # 静默接受等于把 YAML 里的类型笔误藏起来。
        raise ValueError(f"expected_joints must be an integer, got {type(value).__name__}")
    if not 1 <= count <= JOINT_COUNT:
        raise ValueError(f"expected_joints must be in [1, {JOINT_COUNT}]")
    return count
