"""Web card empty-hand commissioning through existing arm_control only."""
from copy import deepcopy
import math
import threading
import time
from .composed import RIGHT_ARM

ARM_NAMES = tuple(n.replace("right_", "left_", 1) for n in RIGHT_ARM) + RIGHT_ARM


class ArmCardProbe:
    def __init__(self, arm, feedback, config, clock=time.time, monotonic=time.monotonic):
        self.arm, self.feedback, self.config = arm, feedback, config
        self.clock, self.monotonic = clock, monotonic
        self.cancelled = threading.Event()
        self.lock = threading.RLock()
        self.last_attempt = None
        self.owned = False
        self.result = {"ok": True, "state": "idle", "hardware_commands_sent": 0,
                       "software_stop_confirmed": None, "physical_stop_confirmed": None}

    def status(self):
        return deepcopy(self.result)

    def current(self):
        packet = self.feedback()
        stamp = packet["header"]["stamp"]
        age = self.clock() - (stamp["sec"] + stamp["nanosec"] / 1e9)
        if not 0 <= age <= .2:
            raise ValueError("ARM_FEEDBACK_STALE")
        names, values = packet["name"], packet["position"]
        if len(names) != len(values) or len(names) != len(set(names)):
            raise ValueError("INVALID_ARM_FEEDBACK")
        q = dict(zip(names, values))
        if set(q) != set(ARM_NAMES) or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in q.values()):
            raise ValueError("COMPLETE_14_JOINT_FEEDBACK_REQUIRED")
        return q

    def run(self, action, confirm, joint=None, delta=0., duration_ms=200):
        with self.lock:
            if self.cancelled.is_set():
                return self.status()
            try:
                if self.config.get("hardware_execution_enabled") is not True or self.config.get("arm_test_enabled") is not True:
                    raise ValueError("HARDWARE_EXECUTION_DISABLED")
                if confirm != "SOFT_OBJECT_SUPERVISED":
                    raise ValueError("SUPERVISION_CONFIRMATION_REQUIRED")
                if self.config.get("arm_test_handover_confirmed") is not True:
                    raise ValueError("HANDOVER_CONFIRMATION_REQUIRED")
                if self.last_attempt is not None and self.monotonic() - self.last_attempt < 5.:
                    return {**self.status(), "ok": False, "code": "RPC_RATE_LIMIT", "retry_after_s": 5. - (self.monotonic() - self.last_attempt)}
                if type(duration_ms) is not int or not 100 <= duration_ms <= 1000:
                    raise ValueError("DURATION_100_TO_1000_MS")
                q = self.current()
                if action == "arm_test_move":
                    if joint not in RIGHT_ARM or isinstance(delta, bool) or not isinstance(delta, (int, float)) or not math.isfinite(delta) or not 0 < abs(delta) <= .01:
                        raise ValueError("RIGHT_ARM_DELTA_MAX_0_01_RAD")
                    q[joint] += delta
                self.last_attempt = self.monotonic()
                if self.cancelled.is_set():
                    return self.status()
                self.owned = True
                reply = self.arm.dispatch("send", {"left": [q[n] for n in ARM_NAMES[:7]],
                    "right": [q[n] for n in RIGHT_ARM], "duration_ms": duration_ms})
                if not isinstance(reply, dict) or reply.get("state") != "published" or reply.get("ok") is False:
                    raise ValueError("ARM_SEND_REJECTED")
                self.result.update(ok=True, state="bounded_command_accepted", code=None,
                    target_rad=q, duration_ms=duration_ms, hardware_commands_sent=self.result["hardware_commands_sent"]+1,
                    meaning="command accepted; physical hold and completion unconfirmed")
                if self.cancelled.is_set():
                    return self.stop()
            except Exception as error:
                self.result.update(ok=False, state="fault", code=str(error))
                if self.owned:
                    self.stop()
            return self.status()

    def request_stop(self):
        self.cancelled.set()

    def stop(self):
        self.request_stop()
        with self.lock:
            if self.owned:
                try:
                    reply = self.arm.dispatch("stop", {})
                    confirmed = isinstance(reply, dict) and reply.get("state") == "idle"
                except Exception:
                    confirmed = False
                self.result["software_stop_confirmed"] = confirmed
                if confirmed:
                    self.owned = False
                else:
                    self.result.update(ok=False, state="fault", code="SOFTWARE_STOP_UNCONFIRMED")
            if self.result["ok"]:
                self.result["state"] = "cancelled"
            return self.status()
