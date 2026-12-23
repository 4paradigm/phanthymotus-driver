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
        if any(len(args[side]) != 7 for side in ("left", "right")):
            raise ValueError("COMPLETE_14_JOINT_TARGET_REQUIRED")
        target = dict(zip(ARM_NAMES, list(args["left"]) + list(args["right"])))
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in target.values()):
            raise ValueError("INVALID_JOINT_TARGET")
        start = self.feedback()
        distance = max(abs(target[n] - start[n]) for n in ARM_NAMES)
        if distance > .101:
            raise ValueError("TARGET_CHANGED_BEFORE_SEQUENCE")
        stage_ms = args["duration_ms"]
        if type(stage_ms) is not int or not 100 <= stage_ms <= 1000:
            raise ValueError("DURATION_100_TO_1000_MS")
        # Quintic easing sampled at stage boundaries. Bound each goal increment
        # to 0.01 rad; actual card-call latency is measured, not assumed zero.
        count = max(2, math.ceil(1.875 * distance / .01))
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
                error = max(abs(measured[n] - previous[n]) for n in ARM_NAMES)
                if error > .03:
                    raise ValueError("TRACKING_ERROR")
                u = index / count
                fraction = 10*u**3 - 15*u**4 + 6*u**5
                goal = {n: start[n] + (target[n]-start[n])*fraction for n in ARM_NAMES}
                started = self.clock()
                if last_call is not None:
                    self.receipt["max_call_start_gap_s"] = max(
                        self.receipt["max_call_start_gap_s"], started-last_call)
                last_call = started
                if self.cancelled.is_set():
                    raise InterruptedError("CANCELLED")
                self.receipt["attempted_arm_calls"] += 1
                reply = self.arm.dispatch("send", {
                    "left": [goal[n] for n in ARM_NAMES[:7]],
                    "right": [goal[n] for n in ARM_NAMES[7:]],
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
                error = max(abs(measured[n]-goal[n]) for n in ARM_NAMES)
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
