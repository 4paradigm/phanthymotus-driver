"""X2 的只读联调数据。只消费已订阅的激光位姿和胯部 IMU，不请求运控服务。"""

import math
import threading
import time
from collections import deque
from typing import NamedTuple, Optional


# AimDK X2 整机标称尺寸，见 README。以对称矩形估算静态外廓，未量测摆臂或跨步包络。
X2_FOOTPRINT = {
    "shape": "box", "half_width": 0.230, "half_length": 0.105,
    "front": 0.105, "rear": 0.105, "height": 1.310, "source": "estimate",
}
MAX_AGE_MS = 500  # 仅用于显示，沿用 Navi 默认观测窗口
_SECOND = 1_000_000_000


def _number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("non-finite number")
    return value


class _Sample(NamedTuple):
    msg: dict
    received_ns: int
    stamp_ns: Optional[int]
    error: str


def _sample(msg):
    # 判定接收时刻是否合法。后来的墙钟追上源时间，也不能让拒绝的样本变有效。
    wall_ns, received_ns = time.time_ns(), time.monotonic_ns()
    try:
        stamp = msg["header"]["stamp"]
        sec, nsec = stamp["sec"], stamp["nanosec"]
        if type(sec) is not int or type(nsec) is not int or not 0 < sec < 2**31 or not 0 <= nsec < _SECOND:
            raise ValueError("timestamp")
        stamp_ns = sec * _SECOND + nsec
    except (KeyError, TypeError, ValueError):
        return _Sample(msg, received_ns, None, "invalid_stamp")
    error = ""
    if stamp_ns > wall_ns:
        error = "future_stamp"
    elif wall_ns - stamp_ns >= MAX_AGE_MS * 1_000_000:
        error = "stale"
    return _Sample(msg, received_ns, stamp_ns, error)


def _timing(sample, wall_ns, now_ns):
    result = {"status": "missing", "age_ms": None, "received_age_ms": None}
    if sample is None:
        return result
    result["received_age_ms"] = (now_ns - sample.received_ns) / 1e6
    if sample.stamp_ns is not None:
        result["stamp_ns"] = sample.stamp_ns
        result["age_ms"] = (wall_ns - sample.stamp_ns) / 1e6
    if sample.error:
        return dict(result, status=sample.error)
    ages = (result["age_ms"], result["received_age_ms"])
    if min(ages) < 0:
        return dict(result, status="future_stamp")
    if max(ages) >= MAX_AGE_MS:
        return dict(result, status="stale")
    return dict(result, status="fresh")


def _pose(msg):
    # AimDK 公开的 /slam/lidar_odom 只承诺 map -> torso_link 位姿。
    if msg["header"]["frame_id"] != "map" or msg["child_frame_id"] != "torso_link":
        raise ValueError("unexpected frame")
    pose = msg["pose"]["pose"]
    x, y, z, w = (_number(pose["orientation"][k]) for k in "xyzw")
    if abs(math.hypot(x, y, z, w) - 1.) > 1e-3:
        raise ValueError("invalid quaternion")
    cos_yaw, sin_yaw = 1 - 2 * (y * y + z * z), 2 * (w * z + x * y)
    if math.hypot(cos_yaw, sin_yaw) < 1e-6:
        raise ValueError("undefined heading")
    pos = pose["position"]
    return _number(pos["x"]), _number(pos["y"]), math.atan2(sin_yaw, cos_yaw)


def _interval(samples, wall_ns, now_ns):
    current = _timing(samples[-1] if samples else None, wall_ns, now_ns)
    result = dict(current, x=None, y=None, yaw=None, interval_ms=None,
                  source="/slam/lidar_odom", frame="torso_link")
    if current["status"] != "fresh":
        return result
    try:
        x, y, yaw = _pose(samples[-1].msg)
        if len(samples) < 2:
            return dict(result, status="need_previous")
        previous = _timing(samples[0], wall_ns, now_ns)
        if previous["status"] != "fresh":
            return dict(result, status="previous_" + previous["status"])
        interval = (current["stamp_ns"] - previous["stamp_ns"]) / _SECOND
        if interval <= 0:
            return dict(result, status="non_increasing_stamp")
        x0, y0, yaw0 = _pose(samples[0].msg)
        # 地图系平移投影至当前 torso_link 的水平朝向，角差取最短弧。
        dx, dy = x - x0, y - y0
        c, s = math.cos(yaw), math.sin(yaw)
        vx = _number((c * dx + s * dy) / interval)
        vy = _number((-s * dx + c * dy) / interval)
        wz = math.remainder(yaw - yaw0, math.tau) / interval
        return dict(result, status="estimate", x=vx, y=vy, yaw=wz, interval_ms=interval * 1000)
    except (KeyError, TypeError, ValueError, OverflowError):
        return dict(result, status="invalid_pose_or_frame")


def _gyro(sample, wall_ns, now_ns):
    result = dict(_timing(sample, wall_ns, now_ns), source="/aima/hal/imu/torso/state",
                  angular_z=None, unit="rad/s")
    if result["status"] != "fresh":
        return result
    msg = sample.msg
    try:
        if msg["header"]["frame_id"] != "base_link":
            return dict(result, status="unexpected_frame")
        # sensor_msgs/Imu 用 -1 表示无此估计。X2 文档说明协方差通常全零。
        if _number(msg["angular_velocity_covariance"][0]) < 0:
            return dict(result, status="unavailable")
        return dict(result, angular_z=_number(msg["angular_velocity"]["z"]))
    except (KeyError, IndexError, TypeError, ValueError, OverflowError):
        return dict(result, status="invalid_gyro")


class X2Feedback:
    def __init__(self):
        self._lock = threading.Lock()
        self._odom = deque(maxlen=2)
        self._odom_error = None
        self._imu = None

    def observe_odom(self, value):
        sample = _sample(value)
        with self._lock:
            # 仍显示最新错误，但不让无效时间挤掉上一次有效的差分基准。
            self._odom_error = sample if sample.error else None
            if not sample.error:
                self._odom.append(sample)

    def observe_imu(self, value):
        sample = _sample(value)
        with self._lock:
            self._imu = sample

    def snapshot(self):
        with self._lock:
            odom = (self._odom_error,) if self._odom_error else tuple(self._odom)
            imu = self._imu
        wall_ns, now_ns = time.time_ns(), time.monotonic_ns()
        return {
            "x": None, "y": None, "yaw": None, "status": "unverified",
            "units": {"x": "m/s", "y": "m/s", "yaw": "rad/s"}, "max_age_ms": MAX_AGE_MS,
            "reason": "原厂未确认底盘三轴实测速度。位姿差分和胯部角速度仅供联调，不能判断停稳。",
            "pose_interval": _interval(odom, wall_ns, now_ns),
            "torso_imu": _gyro(imu, wall_ns, now_ns),
        }
