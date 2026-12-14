"""双握把使能、失效重接通和 A3 双臂目标下发。"""

from __future__ import annotations

import math
import time
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from threading import Event, Lock, Thread, current_thread

from common.teleop_contract import MAX_INPUT_AGE_NS
from teleop_solver import solve_arms
from teleop_trajectory import MAX_JOINT_EXCURSION, Capture, TargetLimit, exceeds_excursion

COMMAND_PERIOD_S = 0.01
COMMAND_PERIOD_NS = 10_000_000
# AimDK 7.1.5 建议的相邻指令间隔。实时跟随在抖动后先保持，轨迹回放仍严格检查。
COMMAND_GAP_NS = 30_000_000
INPUT_AGE_NS = TARGET_AGE_NS = MAX_INPUT_AGE_NS  # 统一从 ADU 收包时算起，求解和发令均不续期。
# 与 G1 实时位置控制一致。滤波步长和输入抖动检测独立于目标有效期。
SMOOTH_TIME_S = 0.12
MAX_SMOOTH_DT_S = 0.05
INPUT_JITTER_NS = 50_000_000
SAMPLE_JITTER_NS = 10_000_000
GUARD_AGE_NS = 250_000_000
MAX_JOINT_RATE = 0.45  # rad/s，首次实机验证使用的速度上限。
MAX_FOLLOWING_ERROR = 0.15  # rad
CONFIRM_HOLD_NS = 1_000_000_000
GRIP_PRESS = 0.65
GRIP_RELEASE = 0.35
REPLAY_START_TOLERANCE = 0.05  # rad
REPLAY_START_STEP = 0.1 * COMMAND_PERIOD_S  # rad，缓慢接入录制起点。
REPLAY_END_TOLERANCE = 0.03  # rad
REPLAY_END_WAIT_NS = 500_000_000


class _HoldAfterGap(Exception):
    """构造消息时发令间隔拉长，提交 DDS 前改为保持上一姿态。"""


@dataclass(frozen=True)
class Pose:
    """PICO 跟踪坐标系中的位置与 XYZW 姿态。"""

    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]

    @classmethod
    def from_controller(cls, controller):
        return cls(tuple(controller["position"]), tuple(controller["orientation_xyzw"]))

    def relative_to(self, origin):
        x, y, z, w = self.orientation
        a, b, c, d = origin.orientation
        rotation = (
            x * d - w * a - y * c + z * b,
            y * d - w * b - z * a + x * c,
            z * d - w * c - x * b + y * a,
            w * d + x * a + y * b + z * c,
        )
        length = math.sqrt(sum(value * value for value in rotation))
        return Pose(tuple(p - q for p, q in zip(self.position, origin.position)),
                    tuple(value / length for value in rotation))


@dataclass
class _Reference:
    controllers: dict
    wrists: dict
    joints: dict
    alignment: object


@dataclass(frozen=True)
class _SolvedTarget:
    sequence: int
    received_at: int
    joints: dict | None
    limit: dict | None = None


@dataclass
class _Replay:
    filename: str
    frames: list
    previous: tuple
    origin: tuple | None = None
    index: int = 0
    started_at: int | None = None
    frame_at: int | None = None
    active: bool = True


class ArmFollower:
    """仅接受已通过共享校验的帧。所有输出、停止和输入事件经过同一把锁。"""

    def __init__(self, model, arm_names, robot, *, solver=None, clock=time.monotonic_ns):
        self._model = model
        self._solver = solver
        self._names = arm_names
        self._joint_names = tuple(name for names in arm_names.values() for name in names)
        self._robot = robot
        self._clock = clock
        self._lock = Lock()
        self._stop = Event()
        self._solve_wake = Event()
        self._output_wake = Event()
        self._threads = ()
        self._claimed = False
        self._revision = 0
        self._epoch = None
        self._frame = None
        self._recent_samples = deque(maxlen=4)
        self._recent_delays = deque(maxlen=4)
        self._waiting_next_frame = False
        self._confirmed = False
        self._confirm_from = None
        self._released = False
        self._gripping = False
        self._reference = None
        self._solution = None
        self._last_limit = None
        self._previous = None
        self._last_write = None
        self._grip_at = None
        self._resume_after_ns = None
        self._late_targets = 0
        self._last_target_age_ms = None
        self._last_solve_ms = None
        self._last_solve_feedback_ms = None
        self._last_output_feedback_ms = None
        self._output_feedback_started_at = None
        self._output_schedule = (None, None)
        self._output_lock_waiting = None
        self._output_lock_ms = {"first": None, "relock": None}
        self._last_publish_ms = None
        self._last_dds_publish_ms = None
        self._deadline_status = None
        self._guard_at = None
        self._guard_reason = "waiting_robot_state"
        self._guard_details = {}
        self._require_release = False
        self._input_needs_release = False
        self._reason = "waiting_baseline_confirmation"
        self._capture = None
        self._replay = None

    def start(self):
        self._threads = (
            Thread(target=self._guard_loop, name="a3-teleop-guard", daemon=True),
            Thread(target=self._output_loop, name="a3-teleop-motion", daemon=True),
        )
        if self._replay is None:
            self._threads += (Thread(target=self._solve_loop, name="a3-teleop-ik", daemon=True),)
        started = []
        try:
            if self._replay is None and self._solver is not None:
                self._solver.start()
            for thread in self._threads:
                thread.start()
                started.append(thread)
        except (RuntimeError, OSError, ValueError):
            self._threads = tuple(started)
            self.stop()
            raise

    def stop(self, *, reason="stopped"):
        with self._lock:
            self._stop.set()
            self._solve_wake.set()
            if self._replay is None or self._replay.active:
                self._inhibit(reason)
            self._output_wake.set()
        for thread in self._threads:
            thread.join()
        if self._solver is not None:
            self._solver.close()

    def wait_replay(self, timeout):
        return self._stop.wait(timeout)

    def _note_command_gap(self, now):
        pending = self._output_feedback_started_at
        scheduled_at, tick_started_at = self._output_schedule
        wake_at = now if tick_started_at is None else tick_started_at
        waiting_lock = self._output_lock_waiting
        self._deadline_status = {
            "command_gap_ms": round((now - self._last_write) / 1e6, 3),
            "detected_by": current_thread().name,
            "output_start_lag_ms": (round(max(0, wake_at - scheduled_at) / 1e6, 3)
                                    if scheduled_at is not None else None),
            "output_tick_ms": (round((now - tick_started_at) / 1e6, 3)
                               if tick_started_at is not None else None),
            "last_solve_ms": self._last_solve_ms,
            "last_target_age_ms": self._last_target_age_ms,
            "last_solve_feedback_ms": self._last_solve_feedback_ms,
            "last_output_feedback_ms": self._last_output_feedback_ms,
            "output_feedback_pending_ms": round((now - pending) / 1e6, 3) if pending is not None else None,
            "output_first_lock_ms": self._output_lock_ms["first"],
            "output_relock_ms": self._output_lock_ms["relock"],
            "output_waiting_lock": waiting_lock[0] if waiting_lock else None,
            "output_waiting_lock_ms": round((now - waiting_lock[1]) / 1e6, 3) if waiting_lock else None,
            "last_publish_ms": self._last_publish_ms,
            "last_dds_publish_ms": self._last_dds_publish_ms,
        }

    def _inhibit(self, reason, *, keep_confirmation=False):
        if reason in ("input_timeout", "invalid_input", "tracking_lost", "input_delayed"):
            self._input_needs_release = True
        missed_deadline = reason == "command_deadline_missed" and self._last_write is not None
        if missed_deadline:
            self._note_command_gap(self._clock())
        if self._capture is not None and self._capture.frames:
            self._capture.finish(reason)
        if self._replay is not None and self._replay.active:
            self._replay.active = False
            self._stop.set()
        self._revision += 1
        if not keep_confirmation:
            self._confirmed = False
            self._recent_samples.clear()
            self._recent_delays.clear()
        self._confirm_from = None
        self._gripping = False
        self._grip_at = None
        self._resume_after_ns = None
        self._waiting_next_frame = False
        if not self._stop.is_set():
            self._output_wake.clear()
        self._released = False
        self._reference = None
        self._solution = None
        self._output_feedback_started_at = None
        self._last_write = None
        self._reason = reason
        if self._claimed:
            self._robot.release_teleop_arms()
            self._claimed = False
        if missed_deadline:
            print(f"[teleop] {reason} {self._deadline_status}", flush=True)

    def invalidate_input(self):
        with self._lock:
            self._frame = None
            self._inhibit("invalid_input")

    def _sample_timing(self, frame, delivery):
        """辨认稳定慢采样和相对积压。头显时钟不参与 ADU 的绝对时限判定。"""
        samples = self._recent_samples
        source = frame.get("source_monotonic_ns")
        if source is None or (samples and source <= samples[-1][1]):
            samples.clear()
            self._recent_delays.clear()
        if source is None:
            return False, False
        sequence, received = frame["sequence"], frame["received_monotonic_ns"]
        # 本机交付只看增量，恒定的 60 ms 延迟不应让每一帧被误判为积压。
        previous_delivery = samples[-1][2] if samples else delivery
        samples.append((sequence, source, delivery))
        delay = received - source
        best = min(self._recent_delays, default=delay)
        excess = max(0, delay - best)
        increase = excess + max(0, delivery - previous_delivery)
        if increase > INPUT_JITTER_NS or delivery + excess > INPUT_AGE_NS:
            # 保留序号和采样间隔以判断恢复帧，不用积压帧刷新传输基准。
            return False, True
        self._recent_delays.append(delay)
        if len(samples) < 3 or sequence != samples[-2][0] + 1:
            return False, False
        # 与前两个间隔之一相符即可，一次抖动后不必重新等待整个窗口。
        period = source - samples[-2][1]
        if not INPUT_JITTER_NS < period <= INPUT_AGE_NS:
            return False, False
        matches = any(samples[i][0] == samples[i-1][0] + 1
                      and abs(period - (samples[i][1] - samples[i-1][1])) <= SAMPLE_JITTER_NS
                      for i in range(1, len(samples) - 1))
        return matches, False

    def observe(self, frame):
        with self._lock:
            if self._stop.is_set():
                return
            epoch = frame["connection_epoch"], frame["space_epoch"]
            stamp = frame["received_monotonic_ns"]
            now = self._clock()
            previous_stamp = self._frame["received_monotonic_ns"] if self._frame is not None else None
            if epoch != self._epoch:
                if self._epoch is not None:
                    self._input_needs_release = True
                self._inhibit("waiting_baseline_confirmation")
                self._epoch = epoch
                self._frame = None
            elif previous_stamp is not None and now - previous_stamp > INPUT_AGE_NS:
                # 即使状态线程没观察到断流，恢复帧也不能延续之前的确认或握把状态。
                self._inhibit("input_timeout")
                self._frame = None
            controllers = [frame[side] for side in self._names]
            if not frame["head_reference"]["tracked"] or not all(hand["tracked"] for hand in controllers):
                self._inhibit("tracking_lost")
                return
            released = all(hand["grip"] <= GRIP_RELEASE for hand in controllers)
            if self._buttons_match(frame, "y", "b"):
                self._inhibit("operator_finished")
                return
            if not 0 <= now - stamp <= INPUT_AGE_NS:
                self._inhibit("input_timeout")
                return
            # 通道被占用时，不能提前积累基准确认时间，也不能保留上次接通资格。
            interlock = self._guard_error(self._clock())
            if interlock:
                self._block_live(interlock)
                return
            # 积压的握把或确认按键不能建立新基准。跟随中遇到收包间断时，先处理
            # 松手、结束等事件，恢复的第一帧不驱动位移，等后续连续输入再求解。
            steady, delayed = self._sample_timing(frame, now - stamp)
            grip_released = any(hand["grip"] <= GRIP_RELEASE for hand in controllers)
            confirming = self._buttons_match(frame, "x", "a")
            if delayed and not self._gripping:
                # 待机时跳过迟到帧，不刷新确认/接通资格的有效期，也不把一次抖动当成断流。
                if not confirming or not released:
                    self._confirm_from = None
                if self._released and not released:
                    self._released = False
                    self._reason = "release_both_grips"
                return
            self._frame = frame
            if delayed and grip_released:
                self._inhibit("input_delayed")
                return
            gap = previous_stamp is not None and stamp - previous_stamp > INPUT_JITTER_NS
            self._waiting_next_frame = self._gripping and (delayed or (gap and not steady))
            if self._waiting_next_frame:
                self._resume_after_ns = max(self._resume_after_ns or 0, stamp)
            if self._require_release or self._input_needs_release:
                if not released or not self._buttons_match(frame, "x", "a", pressed=False):
                    self._reason = ("release_controls_after_interlock" if self._require_release
                                    else "release_controls_after_input_loss")
                    return
                self._require_release = False
                self._input_needs_release = False
                self._reason = "waiting_baseline_confirmation"
                return
            if confirming:
                if self._gripping or not released:
                    self._inhibit("release_both_grips")
                    return
                if self._confirm_from is None:
                    # 需要连续的新鲜输入，单独一帧无法触发基准确认。
                    self._confirmed = self._released = False
                    self._reason = "waiting_baseline_confirmation"
                    self._confirm_from = stamp
                if stamp - self._confirm_from >= CONFIRM_HOLD_NS:
                    self._confirmed = True
                    self._reason = "release_confirmation_buttons"
                return
            self._confirm_from = None
            if not self._confirmed:
                return
            if self._gripping and grip_released:
                self._inhibit("grip_released", keep_confirmation=True)
            if not self._gripping and not self._buttons_match(frame, "x", "a", pressed=False):
                self._released = False
                self._reason = "release_confirmation_buttons"
                return
            if released:
                self._released = True
                self._reason = "grip_to_start"
            if self._released and all(hand["grip"] >= GRIP_PRESS for hand in controllers):
                self._released = False
                self._gripping = True
                self._grip_at = stamp
                self._output_wake.set()
                self._last_solve_ms = self._last_publish_ms = self._last_dds_publish_ms = None
                self._last_solve_feedback_ms = self._last_output_feedback_ms = None
                self._last_target_age_ms = None
                self._reason = "waiting_robot_state"
            if self._gripping and not self._waiting_next_frame:
                self._solve_wake.set()

    @staticmethod
    def _buttons_match(frame, left, right, *, pressed=True):
        # 按键不可用或缺少测量值时，既不算按下也不算松开。
        for side, key in (("left", left), ("right", right)):
            button = frame[side].get("controls", {}).get("buttons", {}).get(key, {})
            if button.get("available") is not True or button.get("pressed") is not pressed:
                return False
        return True

    def _block_live(self, reason):
        if not self._require_release or self._reason != reason:
            self._inhibit(reason)
        self._require_release = True

    def status(self):
        with self._lock:
            status = {"active": self._last_write is not None, "reason": self._reason,
                      "robot_interlock": self._guard_reason, **self._guard_details}
            if self._deadline_status is not None:
                status["last_deadline_miss"] = self._deadline_status.copy()
            if self._replay is None:
                limit = self._solution.limit if self._solution is not None else None
                status["limit"] = limit.copy() if limit else None
                status["last_limit"] = self._last_limit.copy() if self._last_limit else None
                status["target"] = {"max_age_ms": TARGET_AGE_NS // 1_000_000,
                                    "max_wait_ms": INPUT_AGE_NS // 1_000_000,
                                    "last_age_ms": self._last_target_age_ms, "late_count": self._late_targets,
                                    "last_solve_ms": self._last_solve_ms}
            if self._capture is not None:
                status["recording"] = self._capture.status()
            if self._replay is not None:
                status["replay"] = {"filename": self._replay.filename, "active": self._replay.active,
                                    "frame": self._replay.index, "frames": len(self._replay.frames)}
            return status

    def record_start(self):
        with self._lock:
            if self._capture is None:
                reason = self._guard_error(self._clock())
                if reason:
                    raise ValueError(reason)
                self._capture = Capture()
            elif self._capture.reason is not None:
                raise ValueError("save_previous_recording_first")
            return self._capture.status()

    def take_recording(self):
        with self._lock:
            capture, self._capture = self._capture, None
            if capture is not None:
                capture.finish("recording_stopped")
            return capture

    @staticmethod
    def _matches_replay_start(measured, target):
        return not any(abs(q - start) > REPLAY_START_TOLERANCE for q, start in zip(measured, target))

    def start_difference(self, frames):
        """只读比较首帧与当前反馈。ready 仅表示各关节位于起点容差内。"""
        measured = self._ordered_feedback()
        target = frames[0][1]
        return {"ready": self._matches_replay_start(measured, target),
                "target_q": list(target), "current_q": list(measured),
                "joint_delta_rad": [q - start for q, start in zip(measured, target)]}

    def check_replay_pose(self, frames):
        """只读检查实测姿态和轨迹范围，不占用指令通道或设置回放任务。"""
        measured = self._ordered_feedback()
        if not self._matches_replay_start(measured, frames[0][1]):
            raise ValueError("replay_start_pose_mismatch")
        if any(exceeds_excursion(measured, positions) for _, positions in frames):
            raise ValueError("replay_joint_excursion")
        return measured

    def prepare_replay(self, filename, frames):
        self.update_guard()
        with self._lock:
            reason = self._guard_error(self._clock())
            if reason:
                raise ValueError(reason)
            measured = self.check_replay_pose(frames)
            self._replay = _Replay(filename, frames, measured)
            self._reason = "moving_to_start"
            return measured

    def update_guard(self):
        checked_at = self._clock()
        details = {}
        try:
            reason = self._robot.teleop_guard(diagnostics=details)
        except (OSError, RuntimeError, ValueError) as error:
            reason = str(error) or "robot_state_unavailable"
        with self._lock:
            # 等待控制锁不能延长这次运控状态采样的有效期。
            self._guard_at = checked_at
            self._guard_reason = reason
            self._guard_details = details
            if self._stop.is_set():
                return
            if reason:
                if self._replay is None:
                    self._block_live(reason)
                elif self._replay.active:
                    self._inhibit(reason)
            elif self._require_release:
                self._reason = "release_controls_after_interlock"

    def _guard_error(self, now):
        if self._guard_at is None:
            return "waiting_robot_state"
        if now - self._guard_at > GUARD_AGE_NS:
            return "robot_state_stale"
        return self._guard_reason

    def _admission_error(self, now):
        guard_error = self._guard_error(now)
        if guard_error:
            return guard_error
        if self._frame is None or not 0 <= now - self._frame["received_monotonic_ns"] <= INPUT_AGE_NS:
            return "input_timeout"
        if self._last_write is not None and now - self._last_write > INPUT_AGE_NS:
            return "command_deadline_missed"
        return None

    def _output_error(self, now):
        reason = self._admission_error(now)
        if reason:
            return reason
        if self._last_write is None and now - self._grip_at > INPUT_AGE_NS:
            return "solved_input_expired"
        if self._solution is not None and now - self._solution.received_at >= TARGET_AGE_NS:
            return "solved_input_expired"
        return None

    def _make_reference(self, frame, feedback):
        wrists = {side: chain.forward(feedback[side]) for side, chain in self._model.chains.items()}
        return _Reference(
            {side: Pose.from_controller(frame[side]) for side in self._names},
            wrists, feedback, self._model.alignment(frame["head_reference"]["orientation_xyzw"]),
        )

    def _targets(self, revision, frame, reference, feedback):
        targets = {}
        for side in self._names:
            delta = Pose.from_controller(frame[side]).relative_to(reference.controllers[side])
            try:
                targets[side] = self._model.target(reference.wrists[side], delta, reference.alignment)
            except TargetLimit as exc:
                # 本帧不送入逆解，但两臂实测仍须通过与逆解相同的硬限位检查。
                for arm, chain in self._model.chains.items():
                    chain.checked_angles(feedback[arm])
                raise TargetLimit(str(exc), side=side, **exc.details) from exc
        if self._solver is None:
            desired = solve_arms(self._model.chains, targets, feedback, reference.joints)
        else:
            desired = self._solver.solve(revision, frame["sequence"], targets, feedback, origin=reference.joints)
        if not all(math.isfinite(value) for side in self._names for value in desired[side]):
            raise ValueError("non_finite_arm_command")
        for side, angles in desired.items():
            if exceeds_excursion(reference.joints[side], angles):
                offsets = [abs(q - start) for start, q in zip(reference.joints[side], angles)]
                index, offset = max(enumerate(offsets), key=lambda item: item[1])
                raise TargetLimit("joint_excursion_exceeded", side=side, joint_index=index,
                                  excursion_rad=offset, max_excursion_rad=MAX_JOINT_EXCURSION)
        return desired

    def _publish(self, positions, *, check):
        started = self._clock()
        sent_at = None

        def before_publish():
            nonlocal sent_at
            now = self._clock()
            reason = check(now)
            if reason:
                raise ValueError(reason)
            sent_at = now

        try:
            if not self._claimed:
                self._robot.claim_teleop_arms()
                self._claimed = True
            self._robot.publish_teleop_arms(dict(zip(self._joint_names, positions)), before_publish=before_publish)
        finally:
            finished = self._clock()
            self._last_publish_ms = round((finished - started) / 1e6, 3)
            self._last_dds_publish_ms = round((finished - sent_at) / 1e6, 3) if sent_at is not None else None
        return sent_at

    @contextmanager
    def _output_lock(self, phase):
        started = self._clock()
        self._output_lock_waiting = (phase, started)
        with self._lock:
            now = self._clock()
            self._output_lock_waiting = None
            self._output_lock_ms[phase] = round((now - started) / 1e6, 3)
            if phase == "first":
                self._output_lock_ms["relock"] = None
            yield now

    def _ordered_feedback(self):
        feedback = self._robot.teleop_joint_feedback()
        return tuple(q for side in self._names for q in feedback[side])

    def _replay_error(self, now):
        reason = self._guard_error(now)
        if self._last_write is not None and now - self._last_write >= COMMAND_GAP_NS:
            return reason or "command_deadline_missed"
        return reason

    def _tick_replay(self):
        with self._output_lock("first") as now:
            replay = self._replay
            if self._stop.is_set() or not replay.active:
                return
            reason = self._replay_error(now)
            if reason:
                self._inhibit(reason)
                return
            if self._last_write is not None and now - self._last_write < COMMAND_PERIOD_NS:
                return
            revision = self._revision
            feedback_started_at = self._output_feedback_started_at = self._clock()

        # 读取反馈期间允许停止和运控互锁更新。
        try:
            measured = self._ordered_feedback()
            feedback_read_at = self._clock()
        except (OSError, RuntimeError, ValueError) as error:
            with self._lock:
                if revision == self._revision:
                    self._inhibit(str(error) or "arm_command_failed")
            return

        self._output_feedback_started_at = None
        with self._output_lock("relock"):
            if revision != self._revision or self._stop.is_set() or not replay.active:
                return
            self._last_output_feedback_ms = round((feedback_read_at - feedback_started_at) / 1e6, 3)
            now = self._clock()
            reason = self._replay_error(now)
            if reason:
                self._inhibit(reason)
                return
            try:
                if self._last_write is None:
                    if not self._matches_replay_start(measured, replay.frames[0][1]):
                        raise ValueError("replay_start_pose_mismatch")
                    replay.origin = measured
                    replay.previous = measured
                elif any(abs(q - prior) > MAX_FOLLOWING_ERROR for q, prior in zip(measured, replay.previous)):
                    raise ValueError("arm_feedback_deviation")
                if replay.index == len(replay.frames):
                    if all(abs(q - target) <= REPLAY_END_TOLERANCE for q, target in zip(measured, replay.previous)):
                        self._inhibit("replay_completed")
                        return
                    if now - replay.frame_at >= REPLAY_END_WAIT_NS:
                        raise ValueError("replay_end_pose_timeout")
                    position, advance = replay.previous, False
                else:
                    stamp_ns, target = replay.frames[replay.index]
                    if replay.index == 0:
                        position = tuple(q if abs(q - prior) <= REPLAY_START_STEP else
                                         prior + math.copysign(REPLAY_START_STEP, q - prior)
                                         for q, prior in zip(target, replay.previous))
                        advance = position == target
                    else:
                        # 按首帧发送时刻对齐录制时间轴，避免逐帧累积发送周期的偏差。
                        advance = now - replay.started_at >= stamp_ns
                        position = target if advance else replay.previous
                    if exceeds_excursion(replay.origin, position):
                        raise ValueError("replay_joint_excursion")
                sent_at = self._publish(position, check=self._replay_error)
            except (OSError, RuntimeError, ValueError) as error:
                self._inhibit(str(error) or "arm_command_failed")
                return
            self._last_write = sent_at
            replay.previous = position
            if advance:
                if replay.index == 0:
                    replay.started_at = sent_at
                replay.index += 1
                replay.frame_at = sent_at
                self._reason = "settling" if replay.index == len(replay.frames) else "replaying"

    def _solve_latest(self):
        """独立求解最新输入，不在发帧线程内等待逆运动学。"""
        with self._lock:
            if self._stop.is_set() or not self._gripping or self._waiting_next_frame:
                return
            frame = self._frame
            if self._solution is not None and frame["sequence"] == self._solution.sequence:
                return
            started = self._clock()
            reason = self._admission_error(started)
            if reason:
                self._inhibit(reason)
                return
            if started - frame["received_monotonic_ns"] >= TARGET_AGE_NS:
                self._late_targets += 1
                return
            revision, reference = self._revision, self._reference

        try:
            feedback = self._robot.teleop_joint_feedback()
            feedback_read_at = self._clock()
            if reference is None:
                reference = self._make_reference(frame, feedback)
            limit = None
            try:
                desired = self._targets(revision, frame, reference, feedback)
            except TargetLimit as error:
                # 本帧只允许保持。丢弃旧位移目标，照常复核本帧的轮次和原始收包时间。
                desired = None
                limit = dict(error.details, reason=str(error), sequence=frame["sequence"])
                if "joint_index" in limit:
                    limit["joint"] = self._names[limit["side"]][limit["joint_index"]]
        except (OSError, RuntimeError, ValueError, ArithmeticError) as error:
            with self._lock:
                if revision == self._revision:
                    self._inhibit(str(error) or "arm_target_unavailable")
            # 旧会话即使已经松手，损坏的求解通道也不能留给下一轮。只重建通道，不重试目标。
            if str(error) == "ik_worker_failed" and self._solver is not None and not self._stop.is_set():
                try:
                    self._solver.restart()
                except (RuntimeError, OSError) as restart_error:
                    print(f"[teleop] IK restart failed: {restart_error}", flush=True)
            return

        with self._lock:
            if revision != self._revision or self._stop.is_set():
                return
            now = self._clock()
            self._last_solve_ms = round((now - started) / 1e6, 3)
            self._last_solve_feedback_ms = round((feedback_read_at - started) / 1e6, 3)
            age = now - frame["received_monotonic_ns"]
            self._last_target_age_ms = round(age / 1e6, 3)
            previous_at = self._grip_at if self._last_write is None else self._solution.received_at
            if age >= TARGET_AGE_NS or now - previous_at > INPUT_AGE_NS:
                self._late_targets += 1
                self._inhibit("solved_input_expired")
                return
            self._reference = reference
            self._solution = _SolvedTarget(frame["sequence"], frame["received_monotonic_ns"], desired, limit)
            if limit is not None:
                self._last_limit = limit

    def tick(self):
        if self._replay is not None:
            self._tick_replay()
            return
        with self._output_lock("first") as now:
            if self._stop.is_set():
                return
            if not self._gripping:
                return
            reason = self._output_error(now)
            if reason:
                self._inhibit(reason)
                return
            if self._solution is None:
                return
            revision = self._revision
            first = self._last_write is None
            previous = self._reference.joints if first else self._previous
            feedback_started_at = self._output_feedback_started_at = self._clock()

        try:
            feedback = self._robot.teleop_joint_feedback()
            feedback_read_at = self._clock()
            self._output_feedback_started_at = None
            if any(abs(reported - command) > MAX_FOLLOWING_ERROR for side in self._names
                   for reported, command in zip(feedback[side], previous[side])):
                raise ValueError("arm_feedback_deviation")
        except (OSError, RuntimeError, ValueError) as error:
            with self._lock:
                if revision == self._revision:
                    self._inhibit(str(error) or "arm_feedback_unavailable")
            return

        with self._output_lock("relock") as now:
            if revision != self._revision or self._stop.is_set():
                return
            self._last_output_feedback_ms = round((feedback_read_at - feedback_started_at) / 1e6, 3)
            reason = self._output_error(now)
            if reason:
                self._inhibit(reason)
                return
            # 读反馈时可能已有更新的解完成。复核同一轮次后只使用最新解。
            solution = self._solution
            holding = (solution.limit is not None or self._waiting_next_frame
                       or (self._resume_after_ns is not None and solution.received_at <= self._resume_after_ns)
                       or (not first and now - self._last_write >= COMMAND_GAP_NS))
            if first and holding:
                self._reason = "waiting_fresh_target"
                return
            if first:
                # 首帧从当前实测关节角开始。
                positions = feedback
            elif holding:
                positions = previous
            else:
                # 每个周期从上一次成功发令的位置平滑靠近有效目标，不重复求解或追补位移。
                dt = min(MAX_SMOOTH_DT_S, max(0, now - self._last_write) / 1e9)
                alpha = -math.expm1(-dt / SMOOTH_TIME_S)
                step = MAX_JOINT_RATE * min(COMMAND_PERIOD_S, dt)
                positions = {
                    side: tuple(prior + max(-step, min(step, (goal - prior) * alpha))
                                for prior, goal in zip(previous[side], solution.joints[side]))
                    for side in self._names
                }
            angles = tuple(value for side in self._names for value in positions[side])
            if not all(map(math.isfinite, angles)):
                self._inhibit("non_finite_arm_command")
                return

            def check(now):
                reason = self._output_error(now)
                if not reason and not first and not holding and now - self._last_write >= COMMAND_GAP_NS:
                    raise _HoldAfterGap
                return reason

            try:
                try:
                    sent_at = self._publish(angles, check=check)
                except _HoldAfterGap:
                    holding = True
                    positions = previous
                    angles = tuple(value for side in self._names for value in positions[side])
                    sent_at = self._publish(angles, check=check)
            except (OSError, RuntimeError, ValueError) as error:
                self._inhibit(str(error) or "arm_command_failed")
                return
            if not first and sent_at - self._last_write >= COMMAND_GAP_NS:
                # 保留接通和录制。按原始收包时间拦截保持前的所有位移，包括还在求解的目标。
                self._note_command_gap(sent_at)
                self._resume_after_ns = sent_at
                holding = True
            self._previous = positions
            self._last_write = sent_at
            self._reason = "holding_last_command" if holding else "following"
            if self._capture is not None:
                self._capture.append(sent_at, angles)

    def _guard_loop(self):
        while not self._stop.is_set():
            self.update_guard()
            self._stop.wait(0.05)

    def _solve_loop(self):
        while not self._stop.is_set():
            self._solve_wake.wait()
            self._solve_wake.clear()
            self._solve_latest()

    def _output_loop(self):
        deadline = self._clock()
        while not self._stop.is_set():
            if self._replay is None and not self._output_wake.is_set():
                # 空闲会话无需 100 Hz 轮询。停止和双握接通均会唤醒该线程。
                self._output_wake.wait()
                if self._stop.is_set():
                    break
                deadline = self._clock()
            started_at = self._clock()
            self._output_schedule = (deadline, started_at)
            self.tick()
            # 实时跟随时只校正小于 2 ms 的调度偏差，避免逐帧累积。大延迟从本次发令
            # 重新计时，不追赶漏掉的帧。回放仍按录制时间轴和最小发令周期执行。
            issued = max(started_at, self._last_write or started_at)
            if self._replay is not None or issued - deadline >= COMMAND_PERIOD_NS // 5:
                deadline = issued
            deadline += COMMAND_PERIOD_NS
            self._output_schedule = (deadline, None)
            self._stop.wait(max(0, deadline - self._clock()) / 1e9)
