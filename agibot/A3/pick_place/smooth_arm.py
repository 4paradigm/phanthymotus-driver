"""Generate staged joint goals and execute exclusively through arm_control."""
from copy import deepcopy
import math
import threading
import time

from .arm_test import ARM_NAMES


class StagedArmOutput:
    def __init__(self, arm, feedback, *, cancelled, clock=time.monotonic, wait=None):
        self.arm, self.feedback = arm, feedback
        self.cancelled, self.clock = cancelled, clock
        self.wait = wait or cancelled.wait
        self.lock = threading.RLock()
        self.receipt = {}

    def status(self):
        with self.lock:
            return deepcopy(self.receipt)

    def dispatch(self, action, args):
        if action != "send":
            raise ValueError("staged output accepts send only")
        sides = [side for side in ("left", "right") if side in args]
        if not sides or any(len(args[side]) != 7 for side in sides):
            raise ValueError("INVALID_ARM_TARGET")
        selected_names = tuple(name for side in sides for name in ARM_NAMES if name.startswith(side + "_"))
        target = {name: value for side in sides for name, value in zip(
            (name for name in ARM_NAMES if name.startswith(side + "_")), args[side])}
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in target.values()):
            raise ValueError("INVALID_JOINT_TARGET")
        start = self.feedback()
        distance = max(abs(target[n] - start[n]) for n in selected_names)
        if distance > .101:
            raise ValueError("TARGET_CHANGED_BEFORE_SEQUENCE")
        stage_ms = args["duration_ms"]
        if type(stage_ms) is not int or not 100 <= stage_ms <= 1000:
            raise ValueError("DURATION_100_TO_1000_MS")
        # Small arm tests send a single target. ArmCardProbe limits the
        # interval between separate attempts using a monotonic clock.
        count = 1
        with self.lock:
            self.receipt = {"state": "running", "stages": count,
                            "completed_stages": 0, "arm_calls": 0, "attempted_arm_calls": 0,
                            "stage_duration_ms": stage_ms,
                            "max_call_duration_s": 0., "max_call_start_gap_s": 0.,
                            "max_tracking_error_rad": 0., "physical_stop_confirmed": None,
                            "target_rad": deepcopy(target), "stage_trace": []}
        previous = start
        last_call = None
        try:
            for index in range(1, count + 1):
                if self.cancelled.is_set():
                    raise InterruptedError("CANCELLED")
                measured = self.feedback()
                error = max(abs(measured[n] - previous[n]) for n in selected_names)
                if error > .03:
                    raise ValueError("TRACKING_ERROR")
                goal = dict(target)
                started = self.clock()
                if last_call is not None:
                    self.receipt["max_call_start_gap_s"] = max(
                        self.receipt["max_call_start_gap_s"], started-last_call)
                last_call = started
                if self.cancelled.is_set():
                    raise InterruptedError("CANCELLED")
                self.receipt["attempted_arm_calls"] += 1
                reply = self.arm.dispatch("send", {
                    **{side: [goal[n] for n in selected_names if n.startswith(side + "_")]
                       for side in sides},
                    "duration_ms": stage_ms,
                })
                if not isinstance(reply, dict) or reply.get("state") != "published" or reply.get("ok") is False:
                    raise ValueError("ARM_SEND_REJECTED")
                elapsed = self.clock() - started
                with self.lock:
                    self.receipt["arm_calls"] += 1
                    self.receipt["max_call_duration_s"] = max(
                        self.receipt["max_call_duration_s"], elapsed)
                    self.receipt["last_command_rad"] = deepcopy(goal)
                if self.wait(stage_ms / 1000.):
                    raise InterruptedError("CANCELLED")
                measured = self.feedback()
                error = max(abs(measured[n]-goal[n]) for n in selected_names)
                with self.lock:
                    self.receipt["max_tracking_error_rad"] = max(
                        self.receipt["max_tracking_error_rad"], error)
                self.receipt["stage_trace"].append({
                    "index": index, "target_rad": deepcopy(goal),
                    "measured_rad": deepcopy(measured), "tracking_error_rad": error})
                if error > .03:
                    raise ValueError("TRACKING_ERROR")
                previous = goal
                self.receipt["completed_stages"] = index
            self.receipt["state"] = "sequence_sent"
            return {"state": "published", "staged_output": self.status()}
        except Exception as error:
            self.receipt.update(state="cancelled" if isinstance(error, InterruptedError) else "fault",
                                error=str(error))
            raise
