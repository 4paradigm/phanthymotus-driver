"""双握把使能、失效重接通和 A3 双臂目标下发。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from threading import Event, Lock, Thread

COMMAND_PERIOD_S = 0.01
COMMAND_GAP_NS = 30_000_000
INPUT_AGE_NS = 150_000_000
GUARD_AGE_NS = 250_000_000
MAX_JOINT_RATE = 0.45  # rad/s，首次实机验证使用的速度上限。
MAX_FOLLOWING_ERROR = 0.15  # rad
MAX_JOINT_EXCURSION = 0.4  # rad，相对于本次接通时的实测角度。
CONFIRM_HOLD_NS = 1_000_000_000
GRIP_PRESS = 0.65
GRIP_RELEASE = 0.35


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


class ArmFollower:
    """仅接受已通过共享校验的帧。所有输出、停止和输入事件经过同一把锁。"""

    def __init__(self, model, arm_names, robot, *, clock=time.monotonic_ns):
        self._model = model
        self._names = arm_names
        self._robot = robot
        self._clock = clock
        self._lock = Lock()
        self._stop = Event()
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
        self._previous = None
        self._last_write = None
        self._last_sequence = None
        self._desired = None
        self._guard_at = None
        self._guard_reason = "waiting_robot_state"
        self._reason = "waiting_baseline_confirmation"

    def start(self):
        self._threads = (
            Thread(target=self._guard_loop, name="a3-teleop-guard", daemon=True),
            Thread(target=self._output_loop, name="a3-teleop-motion", daemon=True),
        )
        started = []
        try:
            for thread in self._threads:
                thread.start()
                started.append(thread)
        except RuntimeError:
            self._threads = tuple(started)
            self.stop()
            raise

    def stop(self):
        with self._lock:
            self._stop.set()
            self._inhibit("stopped")
        for thread in self._threads:
            thread.join()

    def _inhibit(self, reason, *, keep_confirmation=False):
        self._revision += 1
        if not keep_confirmation:
            self._confirmed = False
        self._confirm_from = None
        self._gripping = False
        self._released = False
        self._reference = None
        self._last_write = None
        self._reason = reason
        if self._claimed:
            self._robot.release_teleop_arms()
            self._claimed = False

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
                self._reason = "waiting_robot_state"

    @staticmethod
    def _pressed(frame, left, right):
        for side, key in (("left", left), ("right", right)):
            button = frame[side].get("controls", {}).get("buttons", {}).get(key, {})
            if button.get("available") is not True or button.get("pressed") is not True:
                return False
        return True

    def status(self):
        with self._lock:
            return {"active": self._last_write is not None, "reason": self._reason,
                    "robot_interlock": self._guard_reason}

    def update_guard(self):
        try:
            reason = self._robot.teleop_guard()
        except (OSError, RuntimeError, ValueError) as error:
            reason = str(error) or "robot_state_unavailable"
        with self._lock:
            self._guard_at = self._clock()
            self._guard_reason = reason
            if reason and self._gripping:
                self._inhibit(reason)

    def _admission_error(self, now):
        if self._guard_at is None or now - self._guard_at > GUARD_AGE_NS:
            return "robot_state_stale"
        if self._guard_reason:
            return self._guard_reason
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
            if any(abs(angle - start) > MAX_JOINT_EXCURSION for angle, start in
                   zip(angles, reference.joints[side])):
                raise ValueError("joint_excursion_exceeded")
            desired[side] = angles
        return desired

    def tick(self):
        with self._lock:
            if self._stop.is_set() or not self._gripping:
                return
            now = self._clock()
            reason = self._admission_error(now)
            if reason:
                self._inhibit(reason)
                return
            revision, frame, reference = self._revision, self._frame, self._reference
            previous, desired, last_sequence = self._previous, self._desired, self._last_sequence

        try:
            feedback = self._robot.teleop_joint_feedback()
            if reference is None:
                reference = self._make_reference(frame, feedback)
                previous = feedback
                desired = self._targets(frame, reference, feedback)
            elif frame["sequence"] != last_sequence:
                desired = self._targets(frame, reference, feedback)
            if any(abs(reported - command) > MAX_FOLLOWING_ERROR for side in self._names
                   for reported, command in zip(feedback[side], previous[side])):
                raise ValueError("arm_feedback_deviation")
            step = MAX_JOINT_RATE * COMMAND_PERIOD_S
            positions = {
                side: tuple(prior + max(-step, min(step, (goal - prior) * 0.25))
                            for prior, goal in zip(previous[side], desired[side]))
                for side in self._names
            }
            if not all(math.isfinite(value) for side in self._names for value in positions[side]):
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
            reason = self._admission_error(now)
            if reason or now - frame["received_monotonic_ns"] >= INPUT_AGE_NS:
                self._inhibit(reason or "solved_input_expired")
                return
            try:
                if not self._claimed:
                    self._robot.claim_teleop_arms()
                    self._claimed = True
                # 一帧包含两侧全部关节，速度与力矩字段由已有发布器置零。
                command = {name: value for side, names in self._names.items()
                           for name, value in zip(names, positions[side])}
                self._robot.publish_teleop_arms(command)
            except (OSError, RuntimeError, ValueError) as error:
                self._inhibit(str(error) or "arm_command_failed")
                return
            self._reference, self._previous, self._desired = reference, positions, desired
            self._last_write, self._last_sequence = now, frame["sequence"]
            self._reason = "following"

    def _guard_loop(self):
        while not self._stop.is_set():
            self.update_guard()
            self._stop.wait(0.05)

    def _output_loop(self):
        deadline = time.monotonic()
        while not self._stop.is_set():
            self.tick()
            deadline += COMMAND_PERIOD_S
            now = time.monotonic()
            if deadline < now:
                deadline = now + COMMAND_PERIOD_S
            self._stop.wait(max(0.0, deadline - time.monotonic()))
