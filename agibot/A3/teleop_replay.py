"""在 A3 卡片的调度循环内回放已校验的双臂轨迹。"""

from collections import deque
import math
import time

from .teleop_executor import ReferenceExecutor, ReferenceFrame, reference_step_seconds
from .teleop_kinematics import (ARM_REFERENCE_LIMIT_RAD_S, JOINT_NAMES, START_SPEED_RAD_S,
                                TRACKING_SPEED_RAD_S, checked_joints)
from .teleop_output import RobotReferenceBus
from .teleop_trajectory import MAX_DURATION_NS, model_limits


REPLAY_START_TOLERANCE = .05  # 起点差异的显示参考，回放从当前实测姿态低速接近。
REPLAY_SPEED_RAD_S = TRACKING_SPEED_RAD_S
ACCELERATED_REPLAY_SPEED_RAD_S = ARM_REFERENCE_LIMIT_RAD_S  # 仅实际倍率大于 1。
MIN_SPEED_SCALE = .5
MAX_SPEED_SCALE = 2.
# 单拍调度和跨进程排队共用此窗口。桥接进程另查相邻发布间隔。
REPLAY_MAX_GAP_NS = 40_000_000
# 单次抖动容差不扩大查找范围，也不延长整段回放预算。
FRAME_BUDGET_NS = 3 * ReferenceExecutor.PERIOD_NS
# 一拍最多覆盖的原始 100 Hz 帧数。限制极密导入轨迹的单次查找开销。
MAX_ADVANCE = int(MAX_SPEED_SCALE * FRAME_BUDGET_NS / ReferenceExecutor.PERIOD_NS)
FEEDBACK_AGE_NS = 150_000_000
TIMEOUT_NS = 90_000_000_000
MAX_PLAYBACK_NS = MAX_DURATION_NS * FRAME_BUDGET_NS // ReferenceExecutor.PERIOD_NS
COMPLETION_TIMEOUT = (TIMEOUT_NS + MAX_PLAYBACK_NS) // 1_000_000_000 + 60
SETTLE_NS = 500_000_000
SETTLE_TOLERANCE_RAD = .03
ZERO = (0.,) * len(JOINT_NAMES)


def _distance(a, b):
    return max(abs(q - p) for q, p in zip(a, b))


def validate_speed_scale(value):
    if type(value) not in (int, float) or not MIN_SPEED_SCALE <= value <= MAX_SPEED_SCALE:
        raise ValueError("invalid_speed_scale")
    return float(value)


def _recording_timing(frames, requested=1.):
    """按整段最快的单关节片段限制倍率，同时预留回放和停稳时间。"""
    if len(frames) < 2 or type(frames[0][0]) is not int or frames[0][0] != 0:
        raise ValueError("trajectory_time")
    # 按原速限速估算最慢的步数，避免缩短慢放和被限回原速时的超时预算。
    step = REPLAY_SPEED_RAD_S * ReferenceExecutor.PERIOD_NS / 1e9
    elapsed = frame_cost = 0
    maximum = MAX_SPEED_SCALE
    for index in range(1, len(frames)):
        t0, prior = frames[index - 1]
        t1, target = frames[index]
        if type(t1) is not int or t1 <= t0:
            raise ValueError("trajectory_time")
        delta = _distance(prior, target)
        if delta:
            maximum = min(maximum, ACCELERATED_REPLAY_SPEED_RAD_S * (t1 - t0) / 1e9 / delta)
        # 到达录制时刻后，按最小步长估算还需几拍。
        cost = max(1, math.ceil((delta - 1e-12) / step)) * FRAME_BUDGET_NS
        elapsed = max(elapsed, t1) + cost
        frame_cost += cost
    # 浮点角度作差后，恰好可执行的 2 倍可能变成 1.9999999999999。
    maximum = max(1., round(maximum, 12))
    scale = min(requested, maximum)
    if scale != 1.:
        # 加速也保留折返点，后续静止段未必能抵消每拍产生的延迟。
        elapsed = math.ceil(frames[-1][0] / scale) + frame_cost
    return maximum, scale, min(elapsed, MAX_PLAYBACK_NS) + SETTLE_NS


def recording_speed_bounds(frames):
    """以最快的单关节片段限制加速。原速仍逐拍执行物理限速。"""
    return MIN_SPEED_SCALE, _recording_timing(frames)[0]


def _turn(previous, target, following):
    # 保留任一关节的折返。另保留关节空间中转向至少 60° 的拐点，
    # 防止其他关节的小幅连续运动掩盖换轴转向。
    incoming = outgoing = dot = 0.
    for a, b, c in zip(previous, target, following):
        u, v = b - a, c - b
        if u * v < 0:
            return True
        incoming += u * u
        outgoing += v * v
        dot += u * v
    return incoming > 0 and outgoing > 0 and 4 * dot * dot <= incoming * outgoing


def _approach(previous, goal, step):
    return tuple(q if abs(q - p) <= step + 1e-12 else p + math.copysign(step, q - p)
                 for p, q in zip(previous, goal))


class Replay:
    """由卡片串行调用 tick/stop。每次最多下发一帧，所有实发和交权都经过 live 总线。"""

    def __init__(self, filename, frames, bus, clock=time.monotonic_ns, speed_scale=1.):
        if not isinstance(bus, RobotReferenceBus):
            raise ValueError("live_reference_bus_required")
        self.filename, self.bus, self.clock = filename, bus, clock
        self._requested = validate_speed_scale(speed_scale)
        self.frames = tuple((stamp, checked_joints(q, model_limits())) for stamp, q in frames)
        self._max_scale, self._scale, self._playback_budget = _recording_timing(self.frames, self._requested)
        self._speed_limit = ACCELERATED_REPLAY_SPEED_RAD_S if self._scale > 1. else REPLAY_SPEED_RAD_S
        self._elapsed_ns = 0
        self.active, self.reason = True, "moving_to_start"
        self._owner = self._previous = self._last_write = None
        self._start_sent = self._end = None
        self._expires = clock() + TIMEOUT_NS
        self._index = 0
        # Only scalar timing data. A child fault may refer to an earlier queued command.
        self._writes = deque(maxlen=16)

    def command_timing(self, submitted_ns, deadline_ns):
        # Multiple hold frames can share a deadline. Never guess from the current cursor.
        if type(submitted_ns) is int:
            for start, end, limit, source, index in reversed(self._writes):
                if start <= submitted_ns <= end and deadline_ns == limit:
                    return {"tick_ns": start, "flushed_ns": end, "deadline_source": source,
                            "source_index": index}
        return {}

    def status(self):
        return {**(self.speed_info() if self.active else {}),
                "filename": self.filename, "active": self.active, "reason": self.reason,
                "frame": self._index, "frames": len(self.frames)}

    def speed_info(self):
        return {"active": self.active, "requested_speed_scale": self._requested,
                "speed_scale": self._scale, "current_speed_scale": self._scale,
                "min_speed_scale": MIN_SPEED_SCALE, "max_speed_scale": self._max_scale}

    def _waypoint(self, gap, step):
        # 仅在完成起点过渡后按固定倍率推进录制时间，发令周期不变。
        self._elapsed_ns += gap * self._scale
        elapsed = round(self._elapsed_ns)
        index = self._index
        stamp, target = self.frames[index]
        if self._scale > 1.:
            # 100 Hz 的一拍可覆盖多帧；只合并限速内、不会越过折返点的相邻帧。
            for _ in range(MAX_ADVANCE - 1):
                if elapsed <= stamp or index + 1 == len(self.frames):
                    break
                following = self.frames[index + 1]
                if _distance(self._previous, target) > step + 1e-12 or _turn(self._previous, target, following[1]):
                    break
                index += 1
                stamp, target = following
            # 保留下一段内的零头，但不能在折返后跨多帧追赶积压。
            if index + 1 < len(self.frames):
                self._elapsed_ns = min(self._elapsed_ns, self.frames[index + 1][0])
        prior_stamp, prior = self.frames[index - 1]
        if elapsed < stamp:
            ratio = (elapsed - prior_stamp) / (stamp - prior_stamp)
            waypoint = tuple(p + ratio * (q - p) for p, q in zip(prior, target))
        else:
            waypoint = target
        position = _approach(self._previous, waypoint, step)
        return index, position, position == target and elapsed >= stamp

    def stop(self, reason="stopped"):
        if self.active:
            self.active, self.reason = False, reason
        if self._owner is not None:
            try:
                self.bus.release(self._owner)
            except Exception:
                # 停稳未确认时总线保留租约。再次 stop 仅重试交权，不得继续回放。
                self.reason = "arm_stop_unconfirmed"
            else:
                self._owner = None
                # A confirmed CUT only acknowledges the stop. The writer can have
                # rejected the last pending command while we were waiting for CUT.
                if self.bus.fault in ("arm_command_expired", "arm_command_write_failed"):
                    self.reason = self.bus.fault

    def tick(self, measured, feedback_ns):
        if self.active:
            try:
                self._tick(checked_joints(measured, model_limits()), feedback_ns)
            except Exception as exc:
                self.stop(str(exc) or "arm_command_failed")

    def _tick(self, measured, feedback_ns):
        now = self.clock()
        if now >= self._expires:
            raise ValueError("replay_timeout")
        if type(feedback_ns) is not int or not 0 <= now - feedback_ns < FEEDBACK_AGE_NS:
            raise ValueError("arm_feedback_stale")
        if self._last_write is None:
            self._owner = self.bus.claim(replay=True)
            self._previous = measured
            gap = ReferenceExecutor.PERIOD_NS
        else:
            gap = now - self._last_write
            if not 0 <= gap <= REPLAY_MAX_GAP_NS:
                raise ValueError("command_deadline_missed")
            if _distance(measured, self._previous) > .15:
                raise ValueError("arm_feedback_deviation")
            if gap < ReferenceExecutor.PERIOD_NS:
                return

        # record 在检查实时控制条件后、写入前再次检查本帧时限。
        base = self._last_write if self._last_write is not None else now
        gap_deadline = base + REPLAY_MAX_GAP_NS + 1
        feedback_deadline = feedback_ns + FEEDBACK_AGE_NS
        deadline = min(self._expires, feedback_deadline, gap_deadline)
        source = "gap" if deadline == gap_deadline else "feedback" if deadline == feedback_deadline else "timeout"
        index = self._index
        limit = START_SPEED_RAD_S if index == 0 else self._speed_limit
        if self._end is not None:
            if now - self._end >= SETTLE_NS:
                raise ValueError("replay_end_pose_timeout")
            if feedback_ns > self._end and _distance(measured, self._previous) <= SETTLE_TOLERANCE_RAD:
                # 这一拍不再 record，也不能把末帧之后出现的急停等故障报告为成功。
                self.bus._check()
                self.stop("replay_completed")
                return
            if self._end + SETTLE_NS < deadline:
                deadline, source = self._end + SETTLE_NS, "end_settle"
            position, advance = self._previous, False
        else:
            dt = reference_step_seconds(gap, self.bus)
            if index == 0:
                # 从实测角度逐步过渡，起点确认后才启动录制时间轴。
                target = self.frames[0][1]
                position = _approach(self._previous, target, limit * dt)
                advance = position == target and _distance(measured, target) <= SETTLE_TOLERANCE_RAD
                if self._start_sent is not None:
                    if now - self._start_sent >= SETTLE_NS:
                        raise ValueError("replay_start_pose_timeout")
                    if self._start_sent + SETTLE_NS < deadline:
                        deadline, source = self._start_sent + SETTLE_NS, "start_settle"
                    advance = advance and feedback_ns > self._start_sent
            else:
                index, position, advance = self._waypoint(gap, limit * dt)

        frame = ReferenceFrame(JOINT_NAMES, position, ZERO, ZERO, index, now, deadline,
                               offline=False, rate_limit_rad_s=limit)
        self.bus.record(self._owner, frame)
        self._writes.append((now, self.clock(), deadline, source, index))
        self._index = index
        self._previous, self._last_write = position, now
        if self._index == 0 and self._start_sent is None and position == self.frames[0][1]:
            self._start_sent = now
        if advance:
            if self._index == 0:
                self._expires = max(self._expires, now + self._playback_budget)
            self._index += 1
            if self._index == len(self.frames):
                self._end, self.reason = now, "settling"
            else:
                self.reason = "replaying"
