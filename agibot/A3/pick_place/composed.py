"""Supervised execution composed only from existing A3 card instances."""
from __future__ import annotations

from copy import deepcopy
import math
import time


RIGHT_ARM = tuple(f"right_{part}_joint" for part in (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
    "wrist_roll", "wrist_pitch", "wrist_yaw",
))
LEFT_ARM = tuple(name.replace("right_", "left_", 1) for name in RIGHT_ARM)


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return float(value)


class ExistingCardExecutor:
    """Sequence checked targets through arm_control/hand_control/mc_mode.

    It owns no ROS/DDS publisher.  Cancellation prevents subsequent card calls;
    the underlying arm_control stop ends repeated publication on cancellation.
    """

    def __init__(self, arm_control, hand_control, mode_control, feedback,
                 *, config=None, clock=time.monotonic, wait=None, checker=None):
        self.arm = arm_control
        self.hand = hand_control
        self.mode = mode_control
        self.feedback = feedback
        self.config = dict(config or {})
        self.checker = checker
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
        if len(names) != len(positions) or len(names) != len(set(names)):
            raise RuntimeError("arm feedback names are duplicate or lengths differ")
        values = {str(name): number(value, str(name)) for name, value in zip(names, positions)}
        if any(name not in values for name in LEFT_ARM + RIGHT_ARM):
            raise RuntimeError("both arms feedback is incomplete")
        return {name: values[name] for name in LEFT_ARM + RIGHT_ARM}

    @staticmethod
    def _target(frame):
        return {name: number(frame["q"][name], name) for name in RIGHT_ARM}

    def _arm_call(self, target, burst_ms, status):
        measured = self._arm_feedback()
        status["_arm_attempted"] = True
        result = self.arm.dispatch("send", {
            "left": [measured[name] for name in LEFT_ARM],
            "right": [target[name] for name in RIGHT_ARM],
            "duration_ms": burst_ms,
        })
        if not isinstance(result, dict) or result.get("state") != "published" or result.get("ok") is False:
            reason = result.get("reason", result.get("code", "arm_control rejected")) if isinstance(result, dict) else "invalid arm_control result"
            raise RuntimeError(reason)
        status["arm_calls"] += 1
        status["requested_arm_window_ms"] = status.get("requested_arm_window_ms", 0) + burst_ms
        status["hardware_commands_sent"] += 1

    def _error(self, target):
        actual = self._arm_feedback()
        return max(abs(actual[name] - target[name]) for name in RIGHT_ARM)

    def _settle(self, target, cancel, status, burst_ms, *, target_tolerance=None):
        tolerance = number(self.config.get("settle_tolerance_rad", .08), "settle_tolerance_rad")
        timeout = number(self.config.get("settle_timeout_s", 5.), "settle_timeout_s")
        if not 0 < tolerance <= .3 or not .2 <= timeout <= 20.:
            raise ValueError("invalid settle tolerance or timeout")
        if target_tolerance is not None:
            tolerance = min(tolerance, target_tolerance)
        deadline = self.clock() + timeout
        while True:
            if cancel.is_set():
                raise InterruptedError("operator cancelled execution")
            error = self._error(target)
            status["last_tracking_error_rad"] = error
            if error <= tolerance:
                return
            if self.clock() >= deadline:
                raise RuntimeError(f"right arm did not settle; error={error:.6f} rad")
            self._arm_call(target, burst_ms, status)
            if self.wait(cancel, burst_ms / 1000.):
                raise InterruptedError("operator cancelled execution")

    def _selected(self, trajectory):
        """Keep mandatory endpoints, then split where a shortcut loses fidelity.

        All dense samples remain part of the checked trajectory. Every accepted
        shortcut is checked independently with the original scene when available.
        """
        frames = trajectory["frames"]
        max_delta = number(self.config.get("keypoint_max_delta_rad", .40), "keypoint_max_delta_rad")
        speed = number(trajectory.get("speed_rad_s", .25), "speed_rad_s")
        tolerance = number(self.config.get("keypoint_path_error_rad", .015), "keypoint_path_error_rad")
        if not 0 < max_delta <= .5 or not 0 < tolerance <= .05 or not 0 < speed <= 1.:
            raise ValueError("invalid adaptive keypoint limits")
        # Limit each planned move to a two-second nominal bounded send window.
        # Slower plans automatically retain more waypoints.
        max_delta = min(max_delta, 2. * speed)
        poses = [trajectory["start"]] + [frame["q"] for frame in frames]
        names = tuple(poses[0])
        selected = []

        def shortcut(lo, hi, stay_in_front):
            start, end = poses[lo], poses[hi]
            delta = max(abs(end[n]-start[n]) for n in names)
            direction = [end[n]-start[n] for n in names]
            length2 = sum(v*v for v in direction)
            worst, worst_index = 0., None
            progress = 0.
            for index in range(lo+1, hi):
                offset = [poses[index][n]-start[n] for n in names]
                u = max(0., min(1., sum(a*b for a,b in zip(offset,direction))/length2)) if length2 else 0.
                progress = max(progress, u)
                error = max(max(abs(a-u*b) for a,b in zip(offset,direction)),
                            (progress-u)*delta)
                if error > worst:
                    worst, worst_index = error, index
            eligible = delta <= max_delta and worst <= tolerance
            clear = eligible and (self.checker is None or self.checker.path(
                start, end, max_step_rad=.01, stay_in_front=stay_in_front)["clear"])
            if clear:
                return None
            if hi-lo == 1:
                raise ValueError("adjacent keypoint exceeds limits or collides")
            if worst > tolerance:
                return worst_index
            if delta > max_delta:
                # Use the last reachable dense sample instead of halving the time span.
                # Quintic samples are unevenly spaced in joint space.
                for index in range(lo+1, hi):
                    if max(abs(poses[index][n]-start[n]) for n in names) > max_delta:
                        return max(lo+1, index-1)
                return hi-1
            return (lo+hi)//2

        def select_span(lo, hi, stay_in_front):
            pending = [(lo, hi)]
            while pending:
                start_index, end_index = pending.pop()
                middle = shortcut(start_index, end_index, stay_in_front)
                if middle is None:
                    selected.append((end_index-1, frames[end_index-1]))
                else:
                    pending.extend(((middle, end_index), (start_index, middle)))

        lo = 0
        for index, frame in enumerate(frames):
            key = (frame["phase"], frame.get("waypoint", frame["phase"]))
            next_frame = frames[index+1] if index+1 < len(frames) else None
            next_key = (next_frame["phase"], next_frame.get("waypoint", next_frame["phase"])) if next_frame else None
            if frame.get("event") or key != next_key:
                select_span(lo, index+1, key[1] == "table_entry")
                lo = index+1
        return selected

    def _hand_call_while_holding(self, target, profile, hand_ms, hand_dwell,
                                 cancel, status, burst_ms):
        """Start an arm hold, then issue the hand command and wait its window.

        Existing cards acknowledge publication; hand publication is asynchronous.
        Never advance to another stage before the requested window has elapsed.
        """
        hold_ms = max(burst_ms, hand_ms + math.ceil(hand_dwell * 1000))
        if cancel.is_set():
            raise InterruptedError("operator cancelled execution")
        self._arm_call(target, hold_ms, status)
        if cancel.is_set():
            raise InterruptedError("operator cancelled execution")
        result = self.hand.dispatch("send", {
            "right": profile, "hand_type": "O10Hand", "duration_ms": hand_ms,
        })
        if not isinstance(result, dict) or result.get("state") != "published" or result.get("ok") is False:
            reason = result.get("reason", result.get("code", "hand_control rejected")) if isinstance(result, dict) else "invalid hand_control result"
            raise RuntimeError(reason)
        status["hand_calls"] += 1
        status["hardware_commands_sent"] += 1
        if self.wait(cancel, hold_ms / 1000.):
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
        burst_ms = int(self.config.get("arm_command_burst_ms", 200))
        hand_ms = int(self.config.get("hand_duration_ms", 500))
        hand_dwell = number(self.config.get("hand_dwell_s", .6), "hand_dwell_s")
        if not 100 <= burst_ms <= 500:
            raise ValueError("invalid arm burst")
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

        speed = number(trajectory.get("speed_rad_s", .25), "speed_rad_s")
        if not 0 < speed <= 1.:
            raise ValueError("invalid planned joint speed")
        selected = self._selected(trajectory)
        status = {
            "ok": True, "state": "executing", "result": "executing", "control_state": "moving",
            "phase": "accepted", "trajectory_index": 0, "arm_calls": 0,
            "planned_keypoints": len(selected), "dense_frames": len(frames),
            "reached_keypoints": 0, "requested_arm_window_ms": 0,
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
            previous = start
            for frame_index, frame in selected:
                if cancel.is_set():
                    raise InterruptedError("operator cancelled execution")
                target = self._target(frame)
                planned_delta = max(abs(target[name] - previous[name]) for name in RIGHT_ARM)
                actual_delta = self._error(target)
                duration_ms = max(burst_ms, min(2500, math.ceil(actual_delta / speed * 1000)))
                status.update(phase=frame["phase"], trajectory_index=frame_index + 1,
                              target_duration_ms=duration_ms, target_delta_rad=actual_delta)
                self._arm_call(target, duration_ms, status)
                if self.wait(cancel, duration_ms / 1000.):
                    raise InterruptedError("operator cancelled execution")
                # A small commanded step needs a tighter arrival threshold than a large one.
                self._settle(target, cancel, status, burst_ms,
                             target_tolerance=max(.005, min(.02, planned_delta / 4)))
                status["reached_keypoints"] += 1
                previous = target
                event = frame.get("event")
                if event:
                    profile = close_profile if event == "close" else open_profile
                    self._hand_call_while_holding(
                        target, profile, hand_ms, hand_dwell,
                        cancel, status, burst_ms)
                if update:
                    update(deepcopy(status))
            status.update(state="execution_completed", result="execution_completed",
                          phase="completed", control_state="stream_window_elapsed",
                          resource_retained=False)
        except Exception as error:
            cancelled = isinstance(error, InterruptedError)
            stopped = None
            if status.get("_arm_attempted"):
                try:
                    stopped = self.arm.dispatch("stop", {})
                    stopped = isinstance(stopped, dict) and stopped.get("state") == "idle"
                except Exception:
                    stopped = False
            status.update(ok=cancelled and stopped is not False,
                          state="execution_cancelled" if cancelled else "execution_failed",
                          result="execution_cancelled" if cancelled else "execution_failed",
                          phase="cancelled" if cancelled else status["phase"],
                          control_state="no_command_sent" if stopped is None else ("software_stop_acknowledged" if stopped else "software_stop_unconfirmed"),
                          software_stop_confirmed=stopped, reason=str(error),
                          resource_retained=stopped is False)

        status.pop("_arm_attempted", None)
        return deepcopy(status)
