"""Supervised bounded arm_control adapter. No vendor publisher is created."""
from copy import deepcopy
import threading
import time
from .composed import RIGHT_ARM
from .visual_servo import VisualServo


class LiveArmServo:
    def __init__(self, model, checker, initial, arm, mode, feedback, clock, config):
        if config.get("hardware_execution_enabled") is not True or config.get("visual_servo_execution_enabled") is not True:
            raise ValueError("visual servo hardware execution is disabled")
        if model.side != "right" or arm is None or mode is None:
            raise ValueError("right-arm control dependencies required")
        self.model, self.checker, self.arm, self.mode = model, checker, arm, mode
        self.feedback, self.clock = feedback, clock
        self.controller = VisualServo(model, checker, initial, clock)
        self.last_target = dict(initial)
        self.sent = 0
        self.owned = False
        self.state = "ready"
        self.error = None
        self.last_send = None
        self.last_tracking_error = None
        self.stop_confirmed = None
        self.cancel_event = threading.Event()
        self.io_lock = threading.RLock()
        self.rate_clock = config.get("rate_clock", time.monotonic)
        self.last_attempt = None

    def status(self):
        return {"ok": self.state != "fault", "state": self.state, "code": self.error,
                "hardware_commands_sent": self.sent, "software_stop_confirmed": self.stop_confirmed,
                "physical_stop_confirmed": None, "last_tracking_error_rad": self.last_tracking_error,
                "scope": "supervised_right_arm_approach", "controller": self.controller.status()}

    def _stop(self):
        with self.io_lock:
            if self.owned:
                result = self.arm.dispatch("stop", {})
                self.stop_confirmed = isinstance(result, dict) and result.get("state") == "idle"
                if self.stop_confirmed:
                    self.owned = False
                else:
                    self.state, self.error = "fault", "SOFTWARE_STOP_UNCONFIRMED"

    def cancel(self):
        self.cancel_event.set()
        self.state = "cancelled"
        self.controller.cancel()
        try:
            self._stop()
        except Exception as error:
            self.stop_confirmed = False
            self.state = "fault"
            self.error = str(error)
        return self.status()

    def step(self, observation):
        if self.state in ("fault", "cancelled", "converged"):
            return self.status()
        try:
            now = self.clock()
            if self.last_attempt is not None and self.rate_clock() - self.last_attempt < 5.:
                return self.status()
            measured = self.feedback()
            if not measured or not 0 <= now - measured["captured_at_s"] <= .2:
                raise ValueError("JOINT_FEEDBACK_STALE")
            q = measured["joint_state"]
            self.model.validate(q)
            self.last_tracking_error = max(abs(q[n] - self.last_target[n]) for n in RIGHT_ARM)
            if self.last_tracking_error > .03:
                raise ValueError("TRACKING_ERROR")
            if max(abs(q[n] - self.last_target[n]) for n in q if n not in RIGHT_ARM) > .02:
                raise ValueError("BODY_POSE_CHANGED")
            if not observation or not observation.get("ok"):
                raise ValueError("VISUAL_FEEDBACK_MISSING")
            if not 0 <= now - min(observation["image_stamp"], observation["depth_stamp"]) <= .5:
                raise ValueError("VISUAL_FEEDBACK_STALE")
            self.controller.q = deepcopy(q)
            count = len(self.controller.trace)
            result = self.controller.step(observation)
            if not result["ok"]:
                raise ValueError(result["code"])
            if result["state"] == "converged":
                self.state = "converged"
                self._stop()
                return self.status()
            if len(self.controller.trace) == count:
                return self.status()
            target = self.controller.q
            # Recheck input age after IK and proxy checking.
            if self.clock() - measured["captured_at_s"] > .2:
                raise ValueError("JOINT_FEEDBACK_EXPIRED_DURING_IK")
            if self.clock() - observation["image_stamp"] > .5:
                raise ValueError("VISUAL_FEEDBACK_EXPIRED_DURING_IK")
            with self.io_lock:
                if self.cancel_event.is_set():
                    return self.status()
                self.last_attempt = self.rate_clock()
                # arm_control.send owns the MOTION gate and existing output lease.
                # Include both arms as required by the vendor JointState contract.
                left = [target[n.replace("right_", "left_", 1)] for n in RIGHT_ARM]
                self.owned = True
                result = self.arm.dispatch("send", {"left": left,
                    "right": [target[n] for n in RIGHT_ARM], "duration_ms": 200})
                if not isinstance(result, dict) or result.get("state") != "published" or result.get("ok") is False:
                    raise ValueError("ARM_SEND_REJECTED")
                if self.cancel_event.is_set():
                    self._stop()
                    return self.status()
            self.sent += 1
            self.last_send = self.clock()
            self.last_target = dict(target)
            self.state = "tracking"
        except Exception as error:
            self.state, self.error = "fault", str(error)
            try:
                self._stop()
            except Exception:
                self.stop_confirmed = False
        return self.status()
