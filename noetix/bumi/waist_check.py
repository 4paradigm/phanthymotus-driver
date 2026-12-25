"""One bounded, read-only Bumi status capture. No controller or motor command imports."""
from __future__ import annotations

import json
import math
from pathlib import Path
import re
import statistics
import subprocess
import time
from types import SimpleNamespace

_READER = Path(__file__).resolve().with_name("waist_status")
_FAILURES = {
    1: ("DDS_ERROR", "状态订阅失败，请核对驱动网络和 DDS 配置"),
    2: ("NO_SOURCE", "没有发现 Bumi 状态源，请核对运控板连接和驱动网络"),
    3: ("MULTIPLE_SOURCES", "发现多个状态源，无法确定是哪台机器人"),
    4: ("SOURCE_CHANGED", "采集中状态源发生切换，本次数据已丢弃"),
    5: ("NO_DATA", "发现状态源但没有收到数据"),
    6: ("INVALID_DATA", "关节或 IMU 数据无效，本次数据已丢弃"),
}


def failure(code, message):
    return {"state": "unavailable", "message": f"只读检查未完成。{message}。未下发动作。",
            "reason": code}


def _valid_array(values, length):
    return (isinstance(values, list) and len(values) == length and
            all(type(v) in (float, int) and math.isfinite(v) for v in values))


def _validate(frame):
    if not isinstance(frame, dict):
        raise ValueError("missing status")
    ids = frame["ids"]
    errors = frame["errors"]
    if not (type(frame["mode"]) is int and 0 <= frame["mode"] <= 65535
            and all(type(frame[k]) is int and 0 <= frame[k] < 2**63 for k in ("stamp", "t_ns"))
            and isinstance(ids, list) and len(ids) == 21
            and all(type(i) is int for i in ids) and set(ids) == set(range(21))
            and isinstance(errors, list) and len(errors) == 21
            and all(type(e) is int and 0 <= e <= 65535 for e in errors)
            and all(_valid_array(frame[k], n) for k, n in
                    (("q", 21), ("dq", 21), ("ori", 4), ("gyro", 3), ("acc", 3)))):
        raise ValueError("invalid status")
    waist = frame["q"][ids.index(20)]
    if abs(waist) > 1.58:
        raise ValueError("invalid waist angle")
    return waist


# SDK walk.joint_names -> (DDS motor ID, walk.default_joint_pos in radians).
# example_policy_walk.cpp::updateStateEstimation also translates by name,
# since the policy interleaves left/right limbs. The bundled leg_odometry
# chains and SDK YAML independently check this table in test_bumi_waist_check.
_LEG_REFERENCE = {
    "leg_l1_joint": (4, -.149),  "leg_r1_joint": (14, -.149),
    "leg_l2_joint": (5, 0.),     "leg_r2_joint": (15, 0.),
    "leg_l3_joint": (6, 0.),     "leg_r3_joint": (16, 0.),
    "leg_l4_joint": (7, .322),   "leg_r4_joint": (17, .322),
    "leg_l5_joint": (8, -.172),  "leg_r5_joint": (18, -.172),
    "leg_l6_joint": (9, 0.),     "leg_r6_joint": (19, 0.),
}


class _StandingWindow:
    """Check motion and posture, never infer foot contact or balance."""

    def __init__(self):
        self.reason = None
        self.first_q = None
        self.first_imu = None
        self.imu_changed = False
        self.joints_changed = False

    def observe(self, frame):
        if self.reason:
            return
        self.reason = self._problem(frame)

    def _problem(self, frame):
        if not frame["stamp"]:
            return "电机时间戳为零"
        # Match motion_state's activity threshold and the existing IMU
        # calibration convention (xyzw, gravity included, SI units).
        if max(map(abs, frame["dq"])) >= .15:
            return "关节仍在运动"
        by_id = dict(zip(frame["ids"], frame["q"]))
        q = tuple(by_id[i] for i in range(21))
        if any(abs(by_id[motor] - ref) > .25 for motor, ref in _LEG_REFERENCE.values()):
            return "腿部姿态偏离站姿参考"
        from imu_distance_control import decode_imu
        try:
            world, gyro, _, imu = decode_imu(SimpleNamespace(
                ori=frame["ori"], angular_vel=frame["gyro"], linear_acc=frame["acc"]))
        except ValueError:
            return "IMU 姿态或加速度异常"
        x, y, z, w = frame["ori"]
        # decode_imu already rejected invalid quaternion norms.
        tilt_cos = 1 - 2 * (x*x + y*y) / math.hypot(x, y, z, w)**2
        if tilt_cos < math.cos(math.radians(12)):
            return "机身倾斜过大"
        if math.hypot(*gyro) > .08 or not 8 <= world[2] <= 11 or math.hypot(*world[:2]) > .6:
            return "机身仍在运动或重力方向异常"
        if self.first_q is None:
            self.first_q, self.first_imu = q, imu
        if max(abs(a-b) for a, b in zip(q, self.first_q)) > .04:
            return "关节位置发生变化"
        self.imu_changed |= imu != self.first_imu
        self.joints_changed |= q != self.first_q

    def problem(self, report, arrivals):
        if report["state"] != "sampled":
            return "反馈质量不合格"
        if any(not 0 < b-a <= 100_000_000 for a, b in zip(arrivals, arrivals[1:])):
            return "接收时间不连续"
        if self.reason:
            return self.reason
        if not (self.imu_changed and self.joints_changed):
            return "关节或 IMU 数据疑似冻结"


def summarize(data):
    """Never assign a time unit to a motor timestamp or infer IMU synchronization."""
    lines = data.splitlines()
    if not 1 <= len(lines) <= 1200:
        return failure(*_FAILURES[6])
    stamps, arrivals, angles, modes, errors = [], [], [], set(), {}
    imu_invalid = False
    writer_id = None
    last_received = None
    posture = _StandingWindow()
    for line in lines:
        frame = json.loads(line)
        waist = _validate(frame)
        # Legacy preview fixtures omit the key on every frame. Never invent
        # a writer, or skip source checks on duplicate motor timestamps.
        current = frame.get("writer_id")
        if "writer_id" in frame and (not isinstance(current, str)
                                     or not re.fullmatch(r"[0-9a-f]{32}", current)
                                     or current == "0"*32):
            return failure("INVALID_DATA", "DDS 发布者标识无效，本次数据已丢弃")
        if last_received is not None and current != writer_id:
            return failure(*_FAILURES[4])
        writer_id = current
        stamp, received = frame["stamp"], frame["t_ns"]
        if last_received is not None and (received < last_received or stamp < stamps[-1]):
            return failure("CLOCK_REGRESSION", "电机或接收时间戳回退，无法判定先后顺序")
        last_received = received
        modes.add(frame["mode"])
        for joint, code in zip(frame["ids"], frame["errors"]):
            if code:
                errors.setdefault(joint, set()).add(code)
        if not .9 <= math.hypot(*frame["ori"]) <= 1.1:
            imu_invalid = True
        if stamps and stamp == stamps[-1]:
            continue
        posture.observe(frame)
        stamps.append(stamp)
        arrivals.append(received)
        angles.append(-math.degrees(waist))

    count = len(stamps)
    intervals = [(b-a)/1e6 for a, b in zip(arrivals, arrivals[1:])]
    span = (arrivals[-1]-arrivals[0])/1e6
    duplicate = len(lines)-count
    reasons = []
    if count < 2 or span < 500:
        reasons.append("递增帧覆盖不足半秒")
    if duplicate:
        reasons.append(f"重复时间戳 {duplicate} 帧")
    if len(modes) > 1:
        reasons.append("控制模式有变化")
    if imu_invalid:
        reasons.append("IMU 姿态四元数异常")
    if errors:
        codes = sorted({code for values in errors.values() for code in values})
        reasons.append(f"{len(errors)} 个关节状态码非零（{','.join(map(str, codes[:5]))}）")
    if 20 in errors:
        reasons.append("腰部状态码 " + ",".join(map(str, sorted(errors[20])[:5])))
    issue = "、".join(reasons)
    result = {
        "state": "attention" if reasons else "sampled",
        "source": "dds_robot_status", "unique_frames": count, "duplicate_frames": duplicate,
        "arrival_span_ms": round(span, 2), "workmodes": sorted(modes),
        "imu_orientation_norm_ok": not imu_invalid,
        "joint_status": {str(i): sorted(codes)[:5] for i, codes in sorted(errors.items())},
        "source_stamp_unit": "unknown",
    }
    if intervals:
        result.update(median_arrival_gap_ms=round(statistics.median(intervals), 3),
                      max_arrival_gap_ms=round(max(intervals), 3))
    if not reasons:
        if writer_id and stamps[0] > 0 and min(intervals) > 0:
            result.update(writer_id=writer_id, first_stamp=stamps[0], last_stamp=stamps[-1])
        # Keep the unrounded extrema for tolerance checks, including transients.
        result["waist_range_deg"] = [min(angles), max(angles)]
        angle = angles[-1]
        result["last_waist_deg_right_positive"] = round(angle, 2)
        issue = f"腰角读数 {angle:.2f}°（右正，方向待核）"
    mode = str(next(iter(modes))) if len(modes) == 1 else "变化"
    reason = posture.problem(result, arrivals)
    # A stationary playback window (23) must never grant a new preview.
    result["steady"] = reason is None and modes in ({2}, {23}) and "writer_id" in result
    if not reasons and modes != {2}:
        reason = "仅接受模式 2 下的静止站姿"
    result["standing_screen"] = screen = {
        "passed": reason is None, "reason": reason or "符合静止站姿特征",
        "last_arrival_ns": arrivals[-1],
    }
    message = (f"只读采集，未下发动作。模式 {mode}，21 关节，{count} 个不同时间戳。"
               f"{issue}。{screen['reason']}。未验证站立平衡或实际到位。")
    return {"message": message, **result}


def capture(cancel):
    """Return a summary without persisting raw frames. Never accept paths or commands from MCP."""
    if cancel.is_set():
        return failure("CANCELLED", "已取消")
    try:
        with subprocess.Popen([str(_READER)], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL) as child:
            deadline = time.monotonic()+6
            try:
                while True:
                    if cancel.is_set():
                        return failure("CANCELLED", "已取消")
                    if time.monotonic() >= deadline:
                        return failure("TIMEOUT", "等待读数超时")
                    try:
                        data, _ = child.communicate(timeout=.1)
                        break
                    except subprocess.TimeoutExpired:
                        continue
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
    except OSError:
        return failure("READER_UNAVAILABLE", "无法启动只读采集器，请核对镜像版本")
    if child.returncode:
        if child.returncode not in _FAILURES:
            return failure("READER_EXIT", "采集器异常退出，请核对镜像和运行库")
        return failure(*_FAILURES[child.returncode])
    try:
        result = summarize(data)
    except (KeyError, ValueError, TypeError, OverflowError, RecursionError):
        return failure(*_FAILURES[6])
    return result
