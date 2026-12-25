"""同一帧 /MOTION_INFO 的三轴实测速度。禁止混入指令值或未对时的原厂缓存。"""

from __future__ import annotations

import time
from dataclasses import dataclass


STILL_LIMIT = 0.01  # Per axis, m/s or rad/s. A still sample is never proof of motion.
ROS_MAX_AGE = 0.25
_FLOAT_MAX = float.fromhex("0x1.fffffep+127")
_AXES = (("vel_x", "m/s"), ("vel_y", "m/s"), ("vel_yaw", "rad/s"))


class EmergencyStop(ValueError):
    """A stop seen during control needs explicit reconciliation, even if it clears."""


class FeedbackError(ValueError):
    """Human-readable rejection plus bounded, JSON-safe diagnostics for the same frame."""

    def __init__(self, message, topic, issues, *, age=None, readings=None):
        super().__init__(message)
        self.report = dict(topic=topic, issues=issues, still_limit=STILL_LIMIT,
                           age_ms=None if age is None else round(age * 1000, 3))
        if readings is not None:
            self.report.update(readings)


def motion_topic(nodes):
    return getattr(nodes, "config", {}).get("topics", {}).get("motion_info", "/MOTION_INFO")


def require_motion_source(nodes):
    topic = motion_topic(nodes)
    count = nodes.robot.count_publishers(topic)
    if count == 0:
        raise FeedbackError(f"{topic} 速度反馈发布端缺失", topic, {"source": "missing"})
    if type(count) is not int or count != 1:
        raise FeedbackError(f"{topic} 速度反馈来源冲突，发现 {count} 个发布端", topic, {"source": "conflict"})


@dataclass(frozen=True)
class MotionFeedback:
    topic: str
    received_at: float
    sampled_at: float
    source_ns: int | None
    age: float
    state: int
    gait: int | None
    speeds: tuple[float, float, float]

    def report(self):
        return dict(topic=self.topic, age_ms=round(self.age * 1000, 3),
                    time_source="header.stamp" if self.source_ns is not None else "received",
                    vel_x=self.speeds[0], vel_y=self.speeds[1], vel_yaw=self.speeds[2],
                    motion_state=self.state, gait=self.gait, still_limit=STILL_LIMIT)

    def check_stamp(self, minimum):
        if minimum is not None and (self.source_ns is None or self.source_ns < minimum):
            raise ValueError(f"{self.topic} 源时间丢失或倒退")

    def newer_than(self, previous):
        self.check_stamp(previous.source_ns)
        if self.received_at <= previous.received_at:
            return False
        if previous.source_ns is None:
            return True
        return self.source_ns > previous.source_ns


def _source_stamp(info, topic):
    # M20Nodes explicitly marks firmware without a source stamp as "received".
    header = info.get("header", {})
    if not isinstance(header, dict):
        raise ValueError(f"{topic} 源时间头无效")
    if "stamp" not in header:
        return None
    stamp = header["stamp"]
    if isinstance(stamp, dict):
        sec, ns = stamp.get("sec"), stamp.get("nanosec")
        if type(sec) is int and 0 <= sec < 2**31 and type(ns) is int and 0 <= ns < 10**9:
            return sec * 10**9 + ns or None
    raise ValueError(f"{topic} 源时间 header.stamp 无效")


def read_motion(nodes, *, stationary, ros, after=0.0, require_rl=True):
    max_age = ROS_MAX_AGE if ros else 1.0
    topic = motion_topic(nodes)
    with nodes.lock:
        at = nodes._received_at.get("motion_info")
        info = nodes.values.get("motion_info")
        # The subscriber replaces complete messages; never read axes from different frames.
        now = time.monotonic()
    if at is None or info is None:
        raise FeedbackError(f"{topic} 运动反馈缺失，三轴速度未知，请核对订阅端和话题",
                            topic, {"sample": "missing"})
    if type(at) not in (int, float) or not 0 < at <= now:
        raise FeedbackError(f"{topic} 接收时间无效", topic, {"sample": "invalid_time"})
    age = now - at
    if age >= max_age:
        raise FeedbackError(f"{topic} 运动反馈过期，接收已过 {age*1000:.1f} ms，须小于 {max_age*1000:g} ms",
                            topic, {"sample": "stale"}, age=age)
    if not isinstance(info, dict) or not isinstance(info.get("data"), dict):
        raise FeedbackError(f"{topic} 缺失有效 data，三轴速度未知", topic, {"sample": "invalid"}, age=age)
    data = info["data"]
    state = data.get("motion_state")
    code = state.get("state") if isinstance(state, dict) else None
    if type(code) is not int or code not in (0, 1, 2, 3, 4, 17):
        raise ValueError(f"{topic} 运动状态未知")
    if code == 2:
        raise EmergencyStop(f"{topic} 当前运动状态 2（软急停），停止操作，等待现场确认")
    if require_rl and code != 17:
        raise ValueError(f"{topic} 当前运动状态 {code}，请确认已站稳并进入可移动状态 17")
    stamp = _source_stamp(info, topic)
    if stamp is not None:
        lag = (time.time_ns() - stamp) * 1e-9
        if not -0.1 <= lag < max_age:
            raise ValueError(f"{topic} 源时间异常或过期，主机减消息时间 {lag*1000:.1f} ms，"
                             f"须在 [-100, {max_age*1000:g}) ms 内")
        age = max(age, lag)
    sampled_at = min(at, now - age)
    if sampled_at <= after:
        raise ValueError(f"{topic} 缺少动作后的新运动反馈")
    faults, issues, readings = [], {}, {}
    for key, unit in _AXES:
        speed = data.get(key)
        readings[key] = None
        if key not in data:
            faults.append(f"{key} 缺失")
            issues[key] = "missing"
        elif type(speed) not in (float, int) or not abs(speed) <= _FLOAT_MAX:
            faults.append(f"{key} 无效，需有限数值（{unit}）")
            issues[key] = "invalid"
        else:
            readings[key] = speed
            if stationary and abs(speed) > STILL_LIMIT:
                faults.append(f"底盘尚未静止，{key}={speed} {unit}，绝对值超过 {STILL_LIMIT} {unit}")
                issues[key] = "moving"
            elif ros and abs(speed) >= 1:
                faults.append(f"{key}={speed} {unit} 超出运动反馈范围，绝对值需小于 1 {unit}")
                issues[key] = "out_of_range"
    if faults:
        raise FeedbackError(f"{topic} " + "，".join(faults) + f"（距采样 {age*1000:.1f} ms）",
                            topic, issues, age=age, readings=readings)
    gait = data.get("gait_state")
    gait_code = gait.get("gait") if isinstance(gait, dict) else None
    return MotionFeedback(topic, at, sampled_at, stamp, age, code, gait_code if type(gait_code) is int else None,
                          (data["vel_x"], data["vel_y"], data["vel_yaw"]))
