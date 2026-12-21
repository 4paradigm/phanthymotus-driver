"""Supervised execution composed only from existing A3 card instances."""
from __future__ import annotations

from copy import deepcopy
import math
import threading
import time


RIGHT_ARM = tuple(f"right_{part}_joint" for part in (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
    "wrist_roll", "wrist_pitch", "wrist_yaw",
))


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return float(value)


class ExistingCardExecutor:
    """Sequence checked targets through arm_control/hand_control/mc_mode.

    It owns no ROS/DDS publisher.  Cancellation prevents subsequent card calls;
    the last bounded arm_control burst may continue for at most ``burst_ms``.
    """

    def __init__(self, arm_control, hand_control, mode_control, feedback,
                 *, config=None, clock=time.monotonic, wait=None):
        self.arm = arm_control
        self.hand = hand_control
        self.mode = mode_control
        self.feedback = feedback
        self.config = dict(config or {})
        self.clock = clock
        self.wait = wait or (lambda cancel, seconds: cancel.wait(seconds))

    def _profile(self, key):
        values = self.config.get(key)
        if not isinstance(values, list) or len(values) != 10:
            raise ValueError(f"{key} must contain exactly ten O10Hand channel values")
        values = [number(value, key) for value in values]
        if any(not 0 <= value <= 4096 for value in values):
            raise ValueError(f"{key} values must be in 0..4096")
        return values

    def _arm_feedback(self):
        state = self.feedback("arm_state")
        if not isinstance(state, dict):
            raise RuntimeError("arm feedback is unavailable")
        names, positions = state.get("name", []), state.get("position", [])
        if len(names) != len(positions):
            raise RuntimeError("arm feedback name/position lengths differ")
        values = {str(name): number(value, str(name)) for name, value in zip(names, positions)}
        if any(name not in values for name in RIGHT_ARM):
            raise RuntimeError("right arm feedback is incomplete")
        return {name: values[name] for name in RIGHT_ARM}

    @staticmethod
    def _target(frame):
        return {name: number(frame["q"][name], name) for name in RIGHT_ARM}

    def _arm_call(self, target, burst_ms, status):
        result = self.arm.dispatch("send", {
            "right": [target[name] for name in RIGHT_ARM],
            "duration_ms": burst_ms,
        })
        if not isinstance(result, dict) or result.get("state") != "published" or result.get("ok") is False:
            reason = result.get("reason", result.get("code", "arm_control rejected")) if isinstance(result, dict) else "invalid arm_control result"
            raise RuntimeError(reason)
        status["arm_calls"] += 1
        status["hardware_commands_sent"] += 1

    def _error(self, target):
        actual = self._arm_feedback()
        return max(abs(actual[name] - target[name]) for name in RIGHT_ARM)

    def _settle(self, target, cancel, status, burst_ms):
        tolerance = number(self.config.get("settle_tolerance_rad", .08), "settle_tolerance_rad")
        timeout = number(self.config.get("settle_timeout_s", 5.), "settle_timeout_s")
        if not 0 < tolerance <= .3 or not .2 <= timeout <= 20.:
            raise ValueError("invalid settle tolerance or timeout")
        deadline = self.clock() + timeout
        while True:
            error = self._error(target)
            status["last_tracking_error_rad"] = error
            if error <= tolerance:
                return
            if self.clock() >= deadline:
                raise RuntimeError(f"right arm did not settle; error={error:.6f} rad")
            self._arm_call(target, burst_ms, status)
            if self.wait(cancel, burst_ms / 1000.):
                raise InterruptedError("operator cancelled execution")

    def _selected(self, frames, stride):
        selected = []
        for index, frame in enumerate(frames):
            next_phase = frames[index + 1]["phase"] if index + 1 < len(frames) else None
            if index % stride == 0 or frame.get("event") or next_phase != frame["phase"]:
                selected.append((index, frame))
        return selected

    def _hand_call_while_holding(self, target, profile, hand_ms, hand_dwell,
                                 cancel, status, burst_ms):
        """Keep arm_control publishing while hand_control performs its blocking send.

        Both calls still go through the existing cards.  The helper owns no
        publisher and never sends a guessed release/stop command.
        """
        hold_ms = max(burst_ms, hand_ms + math.ceil(hand_dwell * 1000))
        arm_result = {}
        hold_status = {"arm_calls": 0, "hardware_commands_sent": 0}

        def hold_arm():
            try:
                self._arm_call(target, hold_ms, hold_status)
            except Exception as error:  # surfaced on the owner thread below
                arm_result["error"] = error

        arm_thread = threading.Thread(target=hold_arm, daemon=True,
                                      name="a3-pick-arm-hold")
        arm_thread.start()
        hand_error = None
        try:
            result = self.hand.dispatch("send", {
                "right": profile, "hand_type": "O10Hand", "duration_ms": hand_ms,
            })
            if not isinstance(result, dict) or result.get("state") != "published" or result.get("ok") is False:
                reason = result.get("reason", result.get("code", "hand_control rejected")) if isinstance(result, dict) else "invalid hand_control result"
                raise RuntimeError(reason)
            status["hand_calls"] += 1
            status["hardware_commands_sent"] += 1
        except Exception as error:
            hand_error = error
        # Never begin another stage while the bounded arm hold is still active.
        arm_thread.join(hold_ms / 1000. + .5)
        if arm_thread.is_alive():
            raise RuntimeError("arm_control hold call did not finish in its bounded window")
        status["arm_calls"] += hold_status["arm_calls"]
        status["hardware_commands_sent"] += hold_status["hardware_commands_sent"]
        if "error" in arm_result:
            raise arm_result["error"]
        if hand_error is not None:
            raise hand_error
        if cancel.is_set():
            raise InterruptedError("operator cancelled execution")
        self._settle(target, cancel, status, burst_ms)

    def run(self, trajectory, cancel, update=None):
        if not self.config.get("hardware_execution_enabled", False):
            raise RuntimeError("hardware execution is disabled")
        ready = self.mode.dispatch("get_state", {})
        if not isinstance(ready, dict) or ready.get("current") != "MOTION" or not ready.get("ready_for_motion"):
            raise RuntimeError("mc_mode is not ready for direct arm control")
        open_profile = self._profile("right_hand_open_profile")
        close_profile = self._profile("right_hand_soft_close_profile")
        stride = int(self.config.get("command_stride_frames", 20))
        burst_ms = int(self.config.get("arm_command_burst_ms", 200))
        hand_ms = int(self.config.get("hand_duration_ms", 500))
        hand_dwell = number(self.config.get("hand_dwell_s", .6), "hand_dwell_s")
        if not 1 <= stride <= 50 or not 100 <= burst_ms <= 500:
            raise ValueError("invalid command stride or arm burst")
        if not 100 <= hand_ms <= 2000 or not .1 <= hand_dwell <= 3.:
            raise ValueError("invalid hand duration or dwell")
        if hand_ms + math.ceil(hand_dwell * 1000) > 2500:
            raise ValueError("hand action plus dwell exceeds the 2500 ms bounded hold window")
        frames = trajectory.get("frames")
        if not isinstance(frames, list) or not frames:
            raise ValueError("prepared trajectory has no frames")
        start = {name: number(trajectory["start"][name], name) for name in RIGHT_ARM}
        start_tolerance = number(self.config.get("start_tolerance_rad", .08), "start_tolerance_rad")
        start_error = self._error(start)
        if start_error > start_tolerance:
            raise RuntimeError(f"right arm differs from checked start by {start_error:.6f} rad")

        status = {
            "ok": True, "state": "executing", "result": "executing", "control_state": "moving",
            "phase": "accepted", "trajectory_index": 0, "arm_calls": 0,
            "hand_calls": 0, "hardware_commands_sent": 0,
            "verification_level": "existing_cards_with_joint_feedback",
            "physical_grasp_confirmed": False, "physical_stop_confirmed": None,
            "resource_retained": True,
        }
        try:
            if cancel.is_set():
                raise InterruptedError("operator cancelled execution")
            # Establish a known empty-hand start before approaching the target.
            status["phase"] = "preopen"
            self._hand_call_while_holding(
                start, open_profile, hand_ms, hand_dwell,
                cancel, status, burst_ms)
            if update:
                update(deepcopy(status))
            selected = self._selected(frames, stride)
            for selected_index, (frame_index, frame) in enumerate(selected):
                if cancel.is_set():
                    raise InterruptedError("operator cancelled execution")
                target = self._target(frame)
                self._arm_call(target, burst_ms, status)
                status.update(phase=frame["phase"], trajectory_index=frame_index + 1)
                if self.wait(cancel, burst_ms / 1000.):
                    raise InterruptedError("operator cancelled execution")
                event = frame.get("event")
                next_phase = selected[selected_index + 1][1]["phase"] if selected_index + 1 < len(selected) else None
                if event or next_phase != frame["phase"]:
                    self._settle(target, cancel, status, burst_ms)
                if event:
                    profile = close_profile if event == "close" else open_profile
                    self._hand_call_while_holding(
                        target, profile, hand_ms, hand_dwell,
                        cancel, status, burst_ms)
                if update:
                    update(deepcopy(status))
            status.update(state="execution_completed", result="execution_completed",
                          phase="completed", control_state="released_to_damping",
                          resource_retained=False)
        except InterruptedError as error:
            status.update(ok=True, state="execution_cancelled", result="execution_cancelled",
                          phase="cancelled", control_state="stream_stopped_damping_expected",
                          reason=str(error), resource_retained=False)
        except Exception as error:
            status.update(ok=False, state="execution_failed", result="execution_failed",
                          control_state="stream_stopped_needs_operator", reason=str(error),
                          resource_retained=False)
        return deepcopy(status)
