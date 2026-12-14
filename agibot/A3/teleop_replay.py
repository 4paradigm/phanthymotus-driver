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


def _approach(previous, goal, step):
    return tuple(q if abs(q - p) <= step + 1e-12 else p + math.copysign(step, q - p)
                 for p, q in zip(previous, goal))


def _playback_budget_ns(frames):
    # 到达一帧的录制时刻后，按最小步长估算最多还需要几拍，每拍预留允许的最大间隔。
    # 长录制逐帧估算一次，给起点过渡和最终交权分别预留时间。
    step = REPLAY_SPEED_RAD_S * ReferenceExecutor.PERIOD_NS / 1e9
    elapsed = 0
    previous = frames[0][1]
    for stamp, target in frames[1:]:
        ticks = max(1, math.ceil((_distance(previous, target) - 1e-12) / step))
        elapsed = max(elapsed, stamp) + ticks * ReferenceExecutor.MAX_GAP_NS
        previous = target
    return min(elapsed, MAX_PLAYBACK_NS) + SETTLE_NS


class Replay:
    """由卡片串行调用 tick/stop。每次最多下发一帧，所有实发和交权都经过 live 总线。"""

    def __init__(self, filename, frames, bus, clock=time.monotonic_ns):
        if not isinstance(bus, RobotReferenceBus):
            raise ValueError("live_reference_bus_required")
        self.filename, self.bus, self.clock = filename, bus, clock
        self.frames = tuple((stamp, _joints(q)) for stamp, q in frames)
        if (len(self.frames) < 2 or self.frames[0][0] != 0
                or any(type(stamp) is not int or (i and stamp <= self.frames[i-1][0])
                       for i, (stamp, _) in enumerate(self.frames))):
            raise ValueError("trajectory_time")
        self.active, self.reason = True, "moving_to_start"
        self._owner = self._previous = self._last_write = None
        self._start_sent = self._started = self._end = None
        self._playback_budget = _playback_budget_ns(self.frames)
        self._expires = clock() + TIMEOUT_NS
        self._index = 0

    def status(self):
        return {"filename": self.filename, "active": self.active, "reason": self.reason,
                "frame": self._index, "frames": len(self.frames)}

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
            stamp, target = self.frames[self._index]
            dt = min(gap / 1e9, .02)
            if self._index == 0:
                # 从实测角度逐步过渡，起点确认后才启动录制时间轴。
                position = _approach(self._previous, target, START_SPEED_RAD_S * dt)
                advance = position == target and _distance(measured, target) <= SETTLE_TOLERANCE_RAD
                if self._start_sent is not None:
                    if now - self._start_sent >= SETTLE_NS:
                        raise ValueError("replay_start_pose_timeout")
                    deadline = min(deadline, self._start_sent + SETTLE_NS)
                    advance = advance and feedback_ns > self._start_sent
            else:
                # 用录制时间轴上的相邻帧插值。调度迟到仍按真实发令间隔限速，不跨帧追赶。
                prior_stamp, prior = self.frames[self._index - 1]
                elapsed = now - self._started
                if elapsed < stamp:
                    ratio = (elapsed - prior_stamp) / (stamp - prior_stamp)
                    waypoint = tuple(p + ratio * (q - p) for p, q in zip(prior, target))
                else:
                    waypoint = target
                position = _approach(self._previous, waypoint, REPLAY_SPEED_RAD_S * dt)
                advance = position == target and elapsed >= stamp

        frame = ReferenceFrame(JOINT_NAMES, position, ZERO, ZERO, self._index, now, deadline, offline=False)
        self.bus.record(self._owner, frame)
        self._previous, self._last_write = position, now
        if self._index == 0 and self._start_sent is None and position == self.frames[0][1]:
            self._start_sent = now
        if advance:
            if self._index == 0:
                self._started = now
                # 仅在过渡结束时按需延长一次。短片仍受原 90 秒总时限保护。
                self._expires = max(self._expires, now + self._playback_budget)
            self._index += 1
            if self._index == len(self.frames):
                self._end, self.reason = now, "settling"
            else:
                self.reason = "replaying"
