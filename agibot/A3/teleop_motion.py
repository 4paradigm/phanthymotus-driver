"""双握把使能、失效重接通和 A3 双臂目标下发。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from threading import Event, Lock, Thread

from teleop_trajectory import Capture, exceeds_excursion

COMMAND_PERIOD_S = 0.01
COMMAND_PERIOD_NS = 10_000_000
COMMAND_GAP_NS = 30_000_000
INPUT_AGE_NS = 150_000_000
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
    joints: dict


@dataclass
class _Replay:
    filename: str
    frames: list
    previous: tuple
    origin: tuple | None = None
    index: int = 0
    frame_at: int | None = None
    active: bool = True


class ArmFollower:
    """仅接受已通过共享校验的帧。所有输出、停止和输入事件经过同一把锁。"""

    def __init__(self, model, arm_names, robot, *, clock=time.monotonic_ns):
        self._model = model
        self._names = arm_names
        self._joint_names = tuple(name for names in arm_names.values() for name in names)
        self._robot = robot
        self._clock = clock
        self._lock = Lock()
        self._stop = Event()
        self._solve_wake = Event()
        self._threads = ()
        self._claimed = False
        self._revision = 0
        self._epoch = None
        self._frame = None
        self._confirmed = False
        self._confirm_from = None
        self._released = False
        self._gripping = False
        self._reference = None
        self._solution = None
        self._previous = None
        self._last_write = None
        self._applied_sequence = None
        self._last_solve_ms = None
        self._last_solve_feedback_ms = None
        self._last_output_feedback_ms = None
        self._output_feedback_started_at = None
        self._last_publish_ms = None
        self._deadline_status = None
        self._guard_at = None
        self._guard_reason = "waiting_robot_state"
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
            for thread in self._threads:
                thread.start()
                started.append(thread)
        except RuntimeError:
            self._threads = tuple(started)
            self.stop()
            raise

    def stop(self, *, reason="stopped"):
        with self._lock:
            self._stop.set()
            self._solve_wake.set()
            if self._replay is None or self._replay.active:
                self._inhibit(reason)
        for thread in self._threads:
            thread.join()

    def wait_replay(self, timeout):
        return self._stop.wait(timeout)

    def _inhibit(self, reason, *, keep_confirmation=False):
        missed_deadline = reason == "command_deadline_missed" and self._last_write is not None
        if missed_deadline:
            now = self._clock()
            pending = self._output_feedback_started_at
            self._deadline_status = {
                "command_gap_ms": round((now - self._last_write) / 1e6, 3),
                "last_solve_ms": self._last_solve_ms,
                "last_solve_feedback_ms": self._last_solve_feedback_ms,
                "last_output_feedback_ms": self._last_output_feedback_ms,
                "output_feedback_pending_ms": round((now - pending) / 1e6, 3) if pending is not None else None,
                "last_publish_ms": self._last_publish_ms,
            }
        if self._capture is not None and self._capture.frames:
            self._capture.finish(reason)
        if self._replay is not None and self._replay.active:
            self._replay.active = False
            self._stop.set()
        self._revision += 1
        if not keep_confirmation:
            self._confirmed = False
        self._confirm_from = None
        self._gripping = False
        self._released = False
        self._reference = None
        self._solution = None
        self._applied_sequence = None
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

    def observe(self, frame):
        with self._lock:
            epoch = frame["connection_epoch"], frame["space_epoch"]
            stamp = frame["received_monotonic_ns"]
            if epoch != self._epoch:
                self._inhibit("waiting_baseline_confirmation")
                self._epoch = epoch
            elif self._frame is not None and stamp - self._frame["received_monotonic_ns"] >= INPUT_AGE_NS:
                self._inhibit("input_timeout")
            self._frame = frame
            controllers = [frame[side] for side in self._names]
            if not frame["head_reference"]["tracked"] or not all(hand["tracked"] for hand in controllers):
                self._inhibit("tracking_lost")
                return
            released = all(hand["grip"] <= GRIP_RELEASE for hand in controllers)
            if self._pressed(frame, "y", "b"):
                self._inhibit("operator_finished")
                return
            if self._pressed(frame, "x", "a"):
                if self._gripping or not released:
                    self._inhibit("release_both_grips")
                    return
                if self._confirm_from is None:
                    # 需要连续的新鲜输入，单独一帧无法触发基准确认。
                    self._inhibit("waiting_baseline_confirmation")
                    self._confirm_from = stamp
                if stamp - self._confirm_from >= CONFIRM_HOLD_NS:
                    self._confirmed = True
                    self._reason = "release_confirmation_buttons"
                return
            self._confirm_from = None
            if not self._confirmed:
                return
            if self._gripping and any(hand["grip"] <= GRIP_RELEASE for hand in controllers):
                self._inhibit("grip_released", keep_confirmation=True)
            if released:
                self._released = True
                self._reason = "grip_to_start"
            if self._released and all(hand["grip"] >= GRIP_PRESS for hand in controllers):
                self._released = False
                self._gripping = True
                self._last_solve_ms = self._last_publish_ms = self._deadline_status = None
                self._last_solve_feedback_ms = self._last_output_feedback_ms = None
                self._reason = "waiting_robot_state"
            if self._gripping:
                self._solve_wake.set()

    @staticmethod
    def _pressed(frame, left, right):
        for side, key in (("left", left), ("right", right)):
            button = frame[side].get("controls", {}).get("buttons", {}).get(key, {})
            if button.get("available") is not True or button.get("pressed") is not True:
                return False
        return True

    def status(self):
        with self._lock:
            status = {"active": self._last_write is not None, "reason": self._reason,
                      "robot_interlock": self._guard_reason}
            if self._deadline_status is not None:
                status["last_deadline_miss"] = self._deadline_status.copy()
            if self._capture is not None:
                status["recording"] = self._capture.status()
            if self._replay is not None:
                status["replay"] = {"filename": self._replay.filename, "active": self._replay.active,
                                    "frame": self._replay.index, "frames": len(self._replay.frames)}
            return status

    def record_start(self):
        with self._lock:
            if self._capture is None:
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

    def prepare_replay(self, filename, frames):
        self.update_guard()
        with self._lock:
            reason = self._guard_error(self._clock())
            if reason:
                raise ValueError(reason)
            measured = self._ordered_feedback()
            if any(abs(q - start) > REPLAY_START_TOLERANCE for q, start in zip(measured, frames[0][1])):
                raise ValueError("replay_start_pose_mismatch")
            if any(exceeds_excursion(measured, positions) for _, positions in frames):
                raise ValueError("replay_joint_excursion")
            self._replay = _Replay(filename, frames, measured)
            self._reason = "moving_to_start"
            return measured

    def update_guard(self):
        try:
            reason = self._robot.teleop_guard()
        except (OSError, RuntimeError, ValueError) as error:
            reason = str(error) or "robot_state_unavailable"
        with self._lock:
            self._guard_at = self._clock()
            self._guard_reason = reason
            if reason and (self._gripping or (self._replay is not None and self._replay.active)):
                self._inhibit(reason)

    def _guard_error(self, now):
        if self._guard_at is None or now - self._guard_at > GUARD_AGE_NS:
            return "robot_state_stale"
        return self._guard_reason

    def _admission_error(self, now):
        guard_error = self._guard_error(now)
        if guard_error:
            return guard_error
        if self._frame is None or not 0 <= now - self._frame["received_monotonic_ns"] < INPUT_AGE_NS:
            return "input_timeout"
        if self._last_write is not None and now - self._last_write >= COMMAND_GAP_NS:
            return "command_deadline_missed"
        return None

    def _make_reference(self, frame, feedback):
        wrists = {side: chain.forward(feedback[side]) for side, chain in self._model.chains.items()}
        return _Reference(
            {side: Pose.from_controller(frame[side]) for side in self._names},
            wrists, feedback, self._model.alignment(frame["head_reference"]["orientation_xyzw"]),
        )

    def _targets(self, frame, reference, feedback):
        desired = {}
        for side, chain in self._model.chains.items():
            delta = Pose.from_controller(frame[side]).relative_to(reference.controllers[side])
            target = self._model.target(reference.wrists[side], delta, reference.alignment)
            angles = chain.inverse(target, feedback[side])
            if exceeds_excursion(reference.joints[side], angles):
                raise ValueError("joint_excursion_exceeded")
            desired[side] = angles
        return desired

    def _publish(self, positions):
        started = self._clock()
        try:
            if not self._claimed:
                self._robot.claim_teleop_arms()
                self._claimed = True
            self._robot.publish_teleop_arms(dict(zip(self._joint_names, positions)))
        finally:
            self._last_publish_ms = round((self._clock() - started) / 1e6, 3)

    def _ordered_feedback(self):
        feedback = self._robot.teleop_joint_feedback()
        return tuple(q for side in self._names for q in feedback[side])

    def _tick_replay(self, now):
        replay = self._replay
        reason = self._guard_error(now)
        if self._last_write is not None and now - self._last_write >= COMMAND_GAP_NS:
            reason = reason or "command_deadline_missed"
        if reason:
            self._inhibit(reason)
            return
        if self._last_write is not None and now - self._last_write < COMMAND_PERIOD_NS:
            return

        try:
            measured = self._ordered_feedback()
            if self._last_write is None:
                if any(abs(q - start) > REPLAY_START_TOLERANCE for q, start in zip(measured, replay.frames[0][1])):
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
                self._publish(replay.previous)
                self._last_write = now
                return
            stamp_ns, target = replay.frames[replay.index]
            if replay.index == 0:
                position = tuple(q if abs(q - prior) <= REPLAY_START_STEP else
                                 prior + math.copysign(REPLAY_START_STEP, q - prior)
                                 for q, prior in zip(target, replay.previous))
                advance = position == target
            else:
                advance = now - replay.frame_at >= stamp_ns - replay.frames[replay.index - 1][0]
                position = target if advance else replay.previous
            if exceeds_excursion(replay.origin, position):
                raise ValueError("replay_joint_excursion")
            self._publish(position)
        except (OSError, RuntimeError, ValueError) as error:
            self._inhibit(str(error) or "arm_command_failed")
            return
        self._last_write = now
        replay.previous = position
        if advance:
            replay.index += 1
            replay.frame_at = now
            self._reason = "settling" if replay.index == len(replay.frames) else "replaying"

    def _solve_latest(self):
        """独立求解最新输入，不在发帧线程内等待逆运动学。"""
        with self._lock:
            if self._stop.is_set() or not self._gripping:
                return
            frame = self._frame
            if self._solution is not None and frame["sequence"] == self._solution.sequence:
                return
            started = self._clock()
            reason = self._admission_error(started)
            if reason:
                self._inhibit(reason)
                return
            revision, reference = self._revision, self._reference

        try:
            feedback = self._robot.teleop_joint_feedback()
            feedback_read_at = self._clock()
            if reference is None:
                reference = self._make_reference(frame, feedback)
            desired = self._targets(frame, reference, feedback)
            if not all(math.isfinite(value) for side in self._names for value in desired[side]):
                raise ValueError("non_finite_arm_command")
        except (OSError, RuntimeError, ValueError, ArithmeticError) as error:
            with self._lock:
                if revision == self._revision:
                    self._inhibit(str(error) or "arm_target_unavailable")
            return

        with self._lock:
            if revision != self._revision or self._stop.is_set():
                return
            now = self._clock()
            self._last_solve_ms = round((now - started) / 1e6, 3)
            self._last_solve_feedback_ms = round((feedback_read_at - started) / 1e6, 3)
            if now - frame["received_monotonic_ns"] >= INPUT_AGE_NS:
                self._inhibit("solved_input_expired")
                return
            self._reference = reference
            self._solution = _SolvedTarget(frame["sequence"], frame["received_monotonic_ns"], desired)

    def tick(self):
        with self._lock:
            if self._stop.is_set():
                return
            now = self._clock()
            if self._replay is not None:
                if self._replay.active:
                    self._tick_replay(now)
                return
            if not self._gripping:
                return
            reason = self._admission_error(now)
            if reason:
                self._inhibit(reason)
                return
            solution = self._solution
            if solution is None:
                return
            if now - solution.received_at >= INPUT_AGE_NS:
                self._inhibit("solved_input_expired")
                return
            revision = self._revision
            first = self._last_write is None
            previous = self._reference.joints if first else self._previous
            feedback_started_at = self._output_feedback_started_at = self._clock()

        try:
            feedback = self._robot.teleop_joint_feedback()
            feedback_read_at = self._clock()
            if any(abs(reported - command) > MAX_FOLLOWING_ERROR for side in self._names
                   for reported, command in zip(feedback[side], previous[side])):
                raise ValueError("arm_feedback_deviation")
        except (OSError, RuntimeError, ValueError) as error:
            with self._lock:
                if revision == self._revision:
                    self._inhibit(str(error) or "arm_feedback_unavailable")
            return

        with self._lock:
            if revision != self._revision or self._stop.is_set():
                return
            self._output_feedback_started_at = None
            self._last_output_feedback_ms = round((feedback_read_at - feedback_started_at) / 1e6, 3)
            if first:
                # 首帧从当前实测关节角开始。
                positions = feedback
            elif solution.sequence == self._applied_sequence and self._frame["sequence"] != solution.sequence:
                # 新输入尚在求解时保持最后一次成功下发的姿态。
                positions = previous
            else:
                step = MAX_JOINT_RATE * COMMAND_PERIOD_S
                positions = {
                    side: tuple(prior + max(-step, min(step, (goal - prior) * 0.25))
                                for prior, goal in zip(previous[side], solution.joints[side]))
                    for side in self._names
                }
            angles = tuple(value for side in self._names for value in positions[side])
            if not all(map(math.isfinite, angles)):
                self._inhibit("non_finite_arm_command")
                return
            now = self._clock()
            reason = self._admission_error(now)
            if reason or now - solution.received_at >= INPUT_AGE_NS:
                self._inhibit(reason or "solved_input_expired")
                return
            try:
                # 一帧包含两侧全部关节，速度与力矩字段由已有发布器置零。
                self._publish(angles)
            except (OSError, RuntimeError, ValueError) as error:
                self._inhibit(str(error) or "arm_command_failed")
                return
            self._previous = positions
            self._last_write, self._applied_sequence = now, solution.sequence
            self._reason = "following"
            if self._capture is not None:
                self._capture.append(now, angles)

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
        deadline = time.monotonic()
        while not self._stop.is_set():
            self.tick()
            deadline += COMMAND_PERIOD_S
            now = time.monotonic()
            if deadline < now:
                deadline = now + COMMAND_PERIOD_S
            self._stop.wait(max(0.0, deadline - time.monotonic()))
