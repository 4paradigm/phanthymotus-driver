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
        self.smooth_output = None
        self.result = {"ok": True, "state": "idle", "hardware_commands_sent": 0,
                       "software_stop_confirmed": None, "physical_stop_confirmed": None}

    def status(self):
        result = deepcopy(self.result)
        if self.smooth_output is not None:
            result["staged_output"] = self.smooth_output.status()
            if result["staged_output"].get("state") == "fault":
                result.update(ok=False, state="fault", code=result["staged_output"]["error"])
        return result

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

    def command(self, joint=None, delta=0., duration_ms=200):
        """Build a bounded target from fresh feedback without calling a card."""
        if type(duration_ms) is not int or not 100 <= duration_ms <= 1000:
            raise ValueError("DURATION_100_TO_1000_MS")
        if isinstance(delta, bool) or not isinstance(delta, (int, float)) or not math.isfinite(delta):
            raise ValueError("INVALID_JOINT_DELTA")
        if joint is None and delta != 0:
            raise ValueError("TEST_JOINT_REQUIRED")
        if joint is not None and (joint not in ARM_NAMES or not 0 < abs(delta) <= .1):
            raise ValueError("ARM_DELTA_MAX_0_1_RAD")
        current = self.current()
        q = dict(current)
        if joint is not None:
            q[joint] += delta
        command = {"duration_ms": duration_ms}
        if joint is None:
            command.update(left=[q[n] for n in ARM_NAMES[:7]], right=[q[n] for n in RIGHT_ARM])
        else:
            side = "left" if joint.startswith("left_") else "right"
            names = ARM_NAMES[:7] if side == "left" else RIGHT_ARM
            command[side] = [q[n] for n in names]
        return current, q, command

    def preview(self, joint=None, delta=0., duration_ms=200):
        with self.lock:
            try:
                current, target, command = self.command(joint, delta, duration_ms)
                return {"ok": True, "state": "preview", "current_rad": current,
                        "target_rad": target, "changed_joint": joint, "delta_rad": delta,
                        "command": command, "hardware_commands_sent": 0,
                        "hardware_execution_enabled": self.config.get("hardware_execution_enabled") is True,
                        "arm_test_enabled": self.config.get("arm_test_enabled") is True,
                        "physical_stop_confirmed": None, "motion_ready": False,
                        "meaning": "read-only target preview; execute rereads feedback; no collision check"}
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                return {"ok": False, "state": "preview_rejected", "code": str(error),
                        "hardware_commands_sent": 0, "motion_ready": False}

    def run(self, action, confirm, joint=None, delta=0., duration_ms=200, transport=None):
        with self.lock:
            base_count = self.result["hardware_commands_sent"]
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
                if action not in ("arm_test_hold", "arm_test_move"):
                    raise ValueError("UNKNOWN_ARM_TEST_ACTION")
                if action == "arm_test_move" and joint is None:
                    raise ValueError("TEST_JOINT_REQUIRED")
                if action == "arm_test_hold" and (joint is not None or delta != 0):
                    raise ValueError("HOLD_DOES_NOT_ACCEPT_JOINT_DELTA")
                current, q, command = self.command(joint, delta, duration_ms)
                self.last_attempt = self.monotonic()
                if self.cancelled.is_set():
                    return self.status()
                self.owned = True
                self.smooth_output = transport
                self.result["software_stop_confirmed"] = None
                reply = (transport or self.arm).dispatch("send", command)
                if not isinstance(reply, dict) or reply.get("state") != "published" or reply.get("ok") is False:
                    raise ValueError("ARM_SEND_REJECTED")
                self.result.update(ok=True, state="bounded_command_accepted", code=None,
                    target_rad=q, duration_ms=duration_ms, hardware_commands_sent=base_count + (transport.status()["arm_calls"] if transport else 1),
                    meaning="command accepted; physical hold and completion unconfirmed")
                if self.cancelled.is_set():
                    return self.stop()
            except Exception as error:
                if transport is not None:
                    self.result["hardware_commands_sent"] = base_count + transport.status().get("arm_calls", 0)
                cancelled = isinstance(error, InterruptedError)
                self.result.update(ok=cancelled, state="cancelled" if cancelled else "fault", code=None if cancelled else str(error))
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
