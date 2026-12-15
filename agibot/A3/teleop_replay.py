"""在 A3 卡片的调度循环内回放已校验的双臂轨迹。"""

import math
import time

from .teleop_executor import ReferenceExecutor, ReferenceFrame
from .teleop_kinematics import JOINT_NAMES, finite_vector
from .teleop_output import RobotReferenceBus
from .teleop_trajectory import MAX_DURATION_NS, model_limits


REPLAY_START_TOLERANCE = .05  # 起点差异的显示参考，回放从当前实测姿态低速接近。
START_SPEED_RAD_S = .1
REPLAY_SPEED_RAD_S = .5
MIN_SPEED_SCALE = .5
MAX_SPEED_SCALE = 2.
RAMP_RATE = 2.  # 与 G1 相同，每秒最多改变两个倍率单位。
# 一拍最多覆盖的原始 100 Hz 帧数。限制极密导入轨迹的单次查找开销。
MAX_ADVANCE = int(MAX_SPEED_SCALE * ReferenceExecutor.MAX_GAP_NS / ReferenceExecutor.PERIOD_NS)
FEEDBACK_AGE_NS = 150_000_000
TIMEOUT_NS = 90_000_000_000
# Reserve for a 100 Hz recording played one frame per allowed scheduler tick.
MAX_PLAYBACK_NS = MAX_DURATION_NS * ReferenceExecutor.MAX_GAP_NS // ReferenceExecutor.PERIOD_NS
COMPLETION_TIMEOUT = (TIMEOUT_NS + MAX_PLAYBACK_NS) // 1_000_000_000 + 60
SETTLE_NS = 500_000_000
SETTLE_TOLERANCE_RAD = .03
ZERO = (0.,) * len(JOINT_NAMES)


def _joints(values):
    values = finite_vector(values, len(JOINT_NAMES), "arm_joints")
    if any(not low <= q <= high for q, (low, high) in zip(values, model_limits())):
        raise ValueError("arm_joint_limit")
    return values


def _distance(a, b):
    return max(abs(q - p) for q, p in zip(a, b))


def validate_speed_scale(value):
    if type(value) not in (int, float) or not MIN_SPEED_SCALE <= value <= MAX_SPEED_SCALE:
        raise ValueError("invalid_speed_scale")
    return float(value)


def _recording_timing(frames):
    """单次遍历计算最大倍率，以及原速和最慢回放的独立时限。"""
    if len(frames) < 2 or type(frames[0][0]) is not int or frames[0][0] != 0:
        raise ValueError("trajectory_time")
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
            maximum = min(maximum, REPLAY_SPEED_RAD_S * (t1 - t0) / 1e9 / delta)
        # 到达录制时刻后，按最小步长估算还需几拍，每拍预留允许的最大间隔。
        cost = max(1, math.ceil((delta - 1e-12) / step)) * ReferenceExecutor.MAX_GAP_NS
        elapsed = max(elapsed, t1) + cost
        frame_cost += cost
    # 浮点角度作差后，恰好可执行的 2 倍可能变成 1.9999999999999。
    bounds = MIN_SPEED_SCALE, max(1., round(maximum, 12))
    # 变速时保留折返点会重设时间锚点，后续静止段不能抵消已产生的延迟。
    # 按最慢录制时钟和逐帧开销之和预留，上限仍为原有总时限。
    variable = math.ceil(frames[-1][0] / MIN_SPEED_SCALE) + frame_cost
    return bounds, min(elapsed, MAX_PLAYBACK_NS) + SETTLE_NS, min(variable, MAX_PLAYBACK_NS) + SETTLE_NS


def recording_speed_bounds(frames):
    """以最快的单关节片段限制加速。原速仍逐拍执行物理限速。"""
    return _recording_timing(frames)[0]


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
        self.frames = tuple((stamp, _joints(q)) for stamp, q in frames)
        bounds, self._playback_budget, self._variable_budget = _recording_timing(self.frames)
        self._min_scale, self._max_scale = bounds
        self._goal = min(self._requested, self._max_scale)
        self._anchor = None
        self._lag = 0
        self.active, self.reason = True, "moving_to_start"
        self._owner = self._previous = self._last_write = None
        self._start_sent = self._started = self._end = None
        self._expires = clock() + TIMEOUT_NS
        self._index = 0

    def status(self):
        return {**(self.speed_info() if self.active else {}),
                "filename": self.filename, "active": self.active, "reason": self.reason,
                "frame": self._index, "frames": len(self.frames)}

    def _sample(self, now):
        """在调速锚点上积分线性变速段和后续匀速段。查询不推进时钟。"""
        if self._anchor is None:
            return 0, self._goal
        when, position, scale = self._anchor
        dt = max(0, now - when)
        delta = self._goal - scale
        ramp = min(dt, abs(delta) * 1e9 / RAMP_RATE)
        current = scale + math.copysign(RAMP_RATE * ramp / 1e9, delta)
        return position + (scale + current) * .5 * ramp + self._goal * (dt - ramp), current

    def speed_info(self):
        adjustable = self.active and self._end is None
        stopped_at = self._end if self._end is not None else self._last_write
        _, current = self._sample(self.clock() if adjustable else stopped_at)
        return {"active": adjustable, "requested_speed_scale": self._requested,
                "speed_scale": self._goal, "current_speed_scale": current,
                "min_speed_scale": self._min_scale, "max_speed_scale": self._max_scale}

    def set_speed(self, value):
        if not self.active or self._end is not None:
            raise ValueError("no_adjustable_replay")
        requested = validate_speed_scale(value)
        goal = min(requested, self._max_scale)
        if self._started is not None and goal != self._goal:
            now = self.clock()
            if now < self._expires:
                # 变速时限始终相对起点，反复调速不会续期，也不能恢复过期动作。
                self._expires = max(self._expires, self._started + self._variable_budget)
            position, scale = self._sample(now)
            # 原速逐帧发送时可能落后于录制时间轴。变速从已发位置接续，不能追赶积压。
            self._anchor = now, position - self._lag, scale
            self._lag = 0
        self._requested, self._goal = requested, goal
        return self.speed_info()

    def _waypoint(self, now, step):
        elapsed, scale = self._sample(now)
        index = self._index
        stamp, target = self.frames[index]
        if scale > 1.:
            # 100 Hz 的一拍可覆盖多帧；只合并限速内、不会越过折返点的相邻帧。
            for _ in range(MAX_ADVANCE - 1):
                if elapsed <= stamp or index + 1 == len(self.frames):
                    break
                following = self.frames[index + 1]
                if _distance(self._previous, target) > step + 1e-12 or _turn(self._previous, target, following[1]):
                    break
                index += 1
                stamp, target = following
        prior_stamp, prior = self.frames[index - 1]
        if elapsed < stamp:
            ratio = (elapsed - prior_stamp) / (stamp - prior_stamp)
            waypoint = tuple(p + ratio * (q - p) for p, q in zip(prior, target))
        else:
            waypoint = target
        position = _approach(self._previous, waypoint, step)
        self._lag = max(0, elapsed - stamp)
        if scale > 1. and self._lag and index + 1 < len(self.frames):
            # 折返点必须发出，但保留下一段内的零头，避免每次折返都损失一拍。
            # 积压超过下一帧时才截断，避免迟到后跨多帧追赶。
            next_stamp = self.frames[index + 1][0]
            if elapsed > next_stamp:
                self._anchor = now, next_stamp, scale
                self._lag = next_stamp - stamp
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

    def tick(self, measured, feedback_ns):
        if self.active:
            try:
                self._tick(_joints(measured), feedback_ns)
            except Exception as exc:
                self.stop(str(exc) or "arm_command_failed")

    def _tick(self, measured, feedback_ns):
        now = self.clock()
        if now >= self._expires:
            raise ValueError("replay_timeout")
        if type(feedback_ns) is not int or not 0 <= now - feedback_ns < FEEDBACK_AGE_NS:
            raise ValueError("arm_feedback_stale")
        if self._last_write is None:
            self._owner = self.bus.claim()
            self._previous = measured
            gap = ReferenceExecutor.PERIOD_NS
        else:
            gap = now - self._last_write
            if not 0 <= gap <= ReferenceExecutor.MAX_GAP_NS:
                raise ValueError("command_deadline_missed")
            if _distance(measured, self._previous) > .15:
                raise ValueError("arm_feedback_deviation")
            if gap < ReferenceExecutor.PERIOD_NS:
                return

        # record 在检查实时控制条件后、写入前再次检查本帧时限。
        base = self._last_write if self._last_write is not None else now
        deadline = min(self._expires, feedback_ns + FEEDBACK_AGE_NS, base + ReferenceExecutor.MAX_GAP_NS + 1)
        index = self._index
        if self._end is not None:
            if now - self._end >= SETTLE_NS:
                raise ValueError("replay_end_pose_timeout")
            if feedback_ns > self._end and _distance(measured, self._previous) <= SETTLE_TOLERANCE_RAD:
                # 这一拍不再 record，也不能把末帧之后出现的急停等故障报告为成功。
                self.bus._check()
                self.stop("replay_completed")
                return
            deadline = min(deadline, self._end + SETTLE_NS)
            position, advance = self._previous, False
        else:
            dt = min(gap / 1e9, .02)
            if index == 0:
                # 从实测角度逐步过渡，起点确认后才启动录制时间轴。
                target = self.frames[0][1]
                position = _approach(self._previous, target, START_SPEED_RAD_S * dt)
                advance = position == target and _distance(measured, target) <= SETTLE_TOLERANCE_RAD
                if self._start_sent is not None:
                    if now - self._start_sent >= SETTLE_NS:
                        raise ValueError("replay_start_pose_timeout")
                    deadline = min(deadline, self._start_sent + SETTLE_NS)
                    advance = advance and feedback_ns > self._start_sent
            else:
                index, position, advance = self._waypoint(now, REPLAY_SPEED_RAD_S * dt)

        frame = ReferenceFrame(JOINT_NAMES, position, ZERO, ZERO, index, now, deadline, offline=False)
        self.bus.record(self._owner, frame)
        self._index = index
        self._previous, self._last_write = position, now
        if self._index == 0 and self._start_sent is None and position == self.frames[0][1]:
            self._start_sent = now
        if advance:
            if self._index == 0:
                self._started = now
                self._anchor = now, 0, self._goal
                reserve = self._variable_budget if self._goal != 1. else self._playback_budget
                self._expires = max(self._expires, now + reserve)
            self._index += 1
            if self._index == len(self.frames):
                self._end, self.reason = now, "settling"
            else:
                self.reason = "replaying"
