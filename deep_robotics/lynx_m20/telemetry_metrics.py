"""Read-only metrics for M20's existing nested JSON streams.

The caller owns a separate history per active card and clears it on invalid
input, stale reception, publication error and stop. Never mutate shared input.
"""

import math
import statistics
from collections import Counter, deque


def _integer(value, lower=0, upper=65535):
    if type(value) is not int or not lower <= value <= upper:
        raise ValueError("integer out of range")
    return value


def _number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("finite measurement required")
    return float(value)


def _float32(value):
    value = _number(value)
    if abs(value) > 3.4028234663852886e38:
        raise ValueError("outside SDK float32 range")
    return value


def _advance(sample, history, identity=None):
    """Source clock in ns. Zero is unset. Never compare across a break."""
    stamp = sample["header"]["stamp"]
    now = (_integer(stamp["sec"], 0, 2**31 - 1) * 10**9
           + _integer(stamp["nanosec"], 0, 999_999_999))
    last = history.get("stamp")
    if not now:
        clock = "untimed"
    elif last is None:
        clock = "first"
    elif not last or not 0 < now - last <= 500_000_000 or identity != history["identity"]:
        clock = "reset"
    else:
        history["stamp"] = now
        return "continuous", now - last
    history.clear()
    history.update(stamp=now, identity=identity)
    return clock, None


def _append(history, value):
    if "window" not in history:
        history["window"] = deque(maxlen=16)
    history["window"].append(value)
    return history["window"]


def _slots(sample):
    rows = sample["data"]["joints_data"]
    if not isinstance(rows, list) or len(rows) != 16 or not all(isinstance(r, dict) for r in rows):
        raise ValueError("expected sixteen joint records")
    return rows


def _coverage(sample, history):
    fields = ("data_id", "status_word", "position", "velocity", "torque", "motion_temp", "driver_temp")
    missing = {field: [] for field in fields}
    slots = {}
    for i, row in enumerate(_slots(sample)):
        for field in fields:
            check = _integer if field in ("data_id", "status_word") else _float32
            try:
                check(row.get(field))
            except (ValueError, OverflowError):
                missing[field].append(i)
            else:
                if field == "data_id":
                    slots.setdefault(row[field], []).append(i)
    duplicates = [{"id": key, "slots": indices} for key, indices in slots.items() if len(indices) > 1]
    return {"complete": not any(missing.values()), "missing_slots": missing,
            "duplicate_count": len(duplicates), "duplicates": duplicates}


def _thermal(sample, history):
    rows = _slots(sample)
    motors = [_float32(r["motion_temp"]) for r in rows]
    median = statistics.median(motors)
    return {"median_raw": median, "signed_residuals": [m - median for m in motors],
            "driver_minus_motor": [_float32(r["driver_temp"]) - m for r, m in zip(rows, motors)]}


def _torque(sample, history):
    values = [_float32(r["torque"]) for r in _slots(sample)]
    top = sorted(range(16), key=lambda i: (-abs(values[i]), i))[:3]
    return {"peak_slot": top[0], "top_slots": top, "signed_torque_raw": [values[i] for i in top]}


def _travel(sample, history):
    rows = _slots(sample)
    positions = [_float32(r["position"]) for r in rows]
    clock, _ = _advance(sample, history, tuple(_integer(r["data_id"]) for r in rows))
    window = _append(history, positions)
    baseline = history.setdefault("baseline", positions)
    return {"clock": clock, "window_samples": len(window),
            "range_raw": [max(col) - min(col) for col in zip(*window)] if len(window) > 1 else None,
            "delta_raw": [p - b for p, b in zip(positions, baseline)] if len(window) > 1 else None}


def _status(sample, history):
    rows = _slots(sample)
    words = [_integer(r["status_word"]) for r in rows]
    clock, _ = _advance(sample, history, tuple(_integer(r["data_id"]) for r in rows))
    old = history.get("words")
    history["words"] = words
    masks = [a ^ b for a, b in zip(old, words)] if old else None
    return {"clock": clock, "counts_lsb_first": [sum((w >> i) & 1 for w in words) for i in range(16)],
            "xor_masks": masks, "changed_slots": [i for i, mask in enumerate(masks) if mask] if masks else None}


def _height(sample, history):
    value = _float32(sample["data"]["height"])
    clock, _ = _advance(sample, history)
    baseline = history.setdefault("baseline", value) if clock != "untimed" else None
    return {"clock": clock, "height_raw": value, "baseline_raw": baseline,
            "relative_height_raw": value - baseline if baseline is not None else None}


def _dwell(sample, history):
    data = sample["data"]
    state = _integer(data["motion_state"]["state"], -(2**31), 2**31 - 1)
    gait = _integer(data["gait_state"]["gait"], 0, 2**32 - 1)
    clock, _ = _advance(sample, history)
    now = history["stamp"]
    start = history.setdefault("start", now)
    if history.get("state", state) != state:
        history["previous_s"] = (now - start) / 1e9
        history["start"] = now
    history["state"] = state
    pairs = Counter(_append(history, (state, gait)))
    return {"clock": clock, "state_raw": state, "gait_raw": gait,
            "current_s": (now - history["start"]) / 1e9 if now else None,
            "previous_s": history.get("previous_s"), "distinct_pairs": len(pairs),
            "pairs": [{"state": s, "gait": g, "count": n} for (s, g), n in sorted(pairs.items())]}


def _counter(sample, history):
    number = _integer(sample["header"]["frame_id"], 0, 2**64 - 1)
    clock, _ = _advance(sample, history)
    old = history.get("number")
    history["number"] = number
    status, missing = "initial", None
    if old is not None:
        step = (number - old) % (2**64)
        if step == 0:
            status = "duplicate"
        elif step >= 2**63:
            status = "reverse_or_reset"
        else:
            status = "wrapped" if number < old else "forward"
            missing = step - 1
            # JSON numbers outside JavaScript's exact range lose low bits.
            if missing >= 2**53:
                missing = str(missing)
    return {"clock": clock, "frame_id": str(number), "status": status, "missing_numbers": missing}


def _imu_clock(sample, history):
    frame = sample["header"]["frame_id"]
    if not isinstance(frame, str) or len(frame) > 255:
        raise ValueError("expected an IMU frame name")
    return _advance(sample, history, frame)


def _estimate(sample, field):
    cov = sample[field + "_covariance"]
    if not isinstance(cov, list) or len(cov) != 9:
        raise ValueError("expected a 3x3 covariance")
    values = [_number(x) for x in cov]
    if values[0] == -1:
        return "absent", None
    if min(values[0::4]) < 0:
        raise ValueError("negative variance")
    axes = "xyzw" if field == "orientation" else "xyz"
    vector = tuple(_number(sample[field][k]) for k in axes)
    return "provided" if any(values) else "unknown_covariance", vector


def _estimates(sample, history):
    groups = {}
    norm = None
    for field in ("orientation", "angular_velocity", "linear_acceleration"):
        groups[field], vector = _estimate(sample, field)
        if field == "orientation" and vector is not None:
            norm = _number(math.hypot(*vector))
            if not 0.99 <= norm <= 1.01:
                groups[field] = "invalid_norm"
    count = sum(group in ("unknown_covariance", "provided") for group in groups.values())
    return {"available_count": count, "quaternion_norm": norm, "groups": groups}


def _vector(sample, field):
    _, vector = _estimate(sample, field)
    if vector is None:
        raise ValueError("unavailable IMU estimate")
    return vector


def _direction(sample, history):
    vector = _vector(sample, "linear_acceleration")
    magnitude = _number(math.hypot(*vector))
    return {"magnitude_m_s2": magnitude, "direction": [v / magnitude for v in vector] if magnitude else None}


def _jitter(sample, history):
    clock, dt = _imu_clock(sample, history)
    intervals = _append(history, dt / 1e6) if dt is not None else ()
    return {"clock": clock, "intervals": len(intervals),
            "std_ms": statistics.pstdev(intervals) if len(intervals) >= 2 else None}


def _gyro(sample, history):
    vector = _vector(sample, "angular_velocity")
    clock, dt = _imu_clock(sample, history)
    rows = _append(history, vector)
    rms = acceleration = None
    if dt is not None:
        means = [math.fsum(axis) / len(rows) for axis in zip(*rows)]
        rms = _number(math.hypot(*(v - m for row in rows for v, m in zip(row, means))) / math.sqrt(len(rows)))
        acceleration = [_number((v - last) / (dt / 1e9)) for v, last in zip(vector, rows[-2])]
    return {"clock": clock, "window_samples": len(rows), "rms_rad_s": rms, "rad_s2": acceleration}


def _increment(sample, history):
    q = _vector(sample, "orientation")
    norm = math.hypot(*q)
    if not 0.99 <= norm <= 1.01:
        raise ValueError("invalid attitude quaternion")
    unit = tuple(x / norm for x in q)
    clock, _ = _imu_clock(sample, history)
    old = history.get("unit")
    history["unit"] = unit
    angle = flip = None
    if old is not None:
        # Chord lengths avoid acos precision loss near identical poses.
        minus = math.dist(unit, old)
        plus = math.dist(unit, tuple(-x for x in old))
        flip = plus < minus
        angle = math.degrees(4 * math.atan2(min(minus, plus), max(minus, plus)))
    return {"clock": clock, "angle_deg": angle, "hemisphere_flip": flip}


METRICS = {
    "joints": {
        "joint_field_coverage": (_coverage, "关节 16 槽缺失或无效字段及重复数据 ID"),
        "joint_thermal_offsets": (_thermal, "逐槽驱动与电机温度读数差、电机相对中位数的有符号偏差"),
        "joint_torque_rank": (_torque, "绝对扭矩最大的三个槽位及带符号原始读数"),
        "joint_travel_window": (_travel, "各关节最近 16 帧位置极差及相对本段首帧的偏移"),
        "joint_status_bit_census": (_status, "关节状态字各位置位槽数及相邻帧异或掩码"),
    },
    "motion_info": {
        "motion_height_baseline": (_height, "机身高度原始读数相对连续段首帧的变化"),
        "motion_state_dwell": (_dwell, "按源时间统计状态驻留时长与最近 16 帧的状态步态组合"),
        "motion_counter_audit": (_counter, "遥测帧号重复、跳号、回卷和疑似重置"),
    },
    "imu": {
        "imu_estimate_coverage": (_estimates, "惯性测量估计可用性、协方差标记和四元数模长"),
        "imu_force_direction": (_direction, "加速度幅值与传感器坐标系中的方向余弦，未扣重力"),
        "imu_stamp_jitter": (_jitter, "最近 16 个 IMU 源时间间隔的总体标准差，单位 ms"),
        "imu_gyro_noise_budget": (_gyro, "最近 16 帧去均值角速度合成 RMS 与相邻差商，包含真实运动"),
        "imu_pose_increment": (_increment, "IMU 相邻姿态最短转角与四元数半球切换"),
    },
}
