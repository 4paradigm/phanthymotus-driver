"""Standing elbow workbench. PndControl owns balance, trajectory execution and motors."""

import math
from pathlib import Path
import secrets
import threading
import time
from xml.etree import ElementTree

from arm_jog import (
    CARD, FEEDBACK_MAX_AGE_S, LEASE_S, PROTOCOL, REAL_CONTROL, REAL_READ_ONLY,
    SETTLE_SAMPLES, STANDING, workbench_tool,
)
from arm_jog_feedback import finite_number
from standing_transport import StandingTransport


ELBOW = "dof_pos/elbow_Right"
HEIGHT = "root_pos/z"
TOLERANCE = math.radians(0.5)
STILL = TOLERANCE / FEEDBACK_MAX_AGE_S
MAX_AGE_NS = int(FEEDBACK_MAX_AGE_S * 1e9)


def _limits(names):
    # On-site adam_sp_pro.urdf and the bundled model agree on elbow_Right [-2, 0].
    model = ElementTree.parse(Path(__file__).parent / "resource/adam_pro.urdf")
    bounds = {}
    for joint in model.findall("joint"):
        limit = joint.find("limit")
        if limit is not None:
            bounds["dof_pos/" + joint.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))
    # Missing in the bundled model. Use the V1.4.0 adam_sp_pro.urdf limits.
    for side in ("Left", "Right"):
        bounds["dof_pos/wristRoll_" + side] = (-0.907, 0.907)
    bounds["dof_pos/neckYaw"] = (-1.571, 1.571)
    bounds["dof_pos/neckPitch"] = (-0.873, 0.873)
    bounds[HEIGHT] = (0.6, 1.0)
    return tuple((0, 1000) if name.startswith("dof_pos/hand_") else bounds[name] for name in names)


class StandingJogPlugin:
    PREFIX = CARD

    def __init__(self, config, sp_names, *, clock=time.monotonic):
        self.names = (*sp_names[:3], "dof_pos/neckYaw", "dof_pos/neckPitch", *sp_names[3:])
        self.index = self.names.index(ELBOW)
        self.height = self.names.index(HEIGHT)
        self.limits = _limits(self.names)
        self.enabled = config.get("enable_real_motion") is True
        # Domain 0 is a read-only discovery candidate, never an inferred motion domain.
        domain = config.get("upper_body_domain", None if self.enabled else 0)
        self.io = StandingTransport(domain)
        self.clock = clock
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.started = self.running = False
        self.fault = self.owner = self.target = self.mode_at = None
        self.state = "IDLE"
        self.measured = self.pose = self.speed = None
        self.stamp = 0
        self.received = self.deadline = self.motion_deadline = 0.0
        self.pending = False
        self.problem = None
        self.feedback_error = "feedback_missing"

    def get_tool(self):
        return workbench_tool(STANDING, ["right_elbow"], self.enabled, self.enabled)

    def start(self):
        with self.lifecycle:
            if not self.started:
                try:
                    self.io.start(self)
                except Exception as exc:
                    self.io.close()
                    print(f"[adam] standing ROS unavailable: {exc}", flush=True)
                    self.feedback_error = "dds_unavailable"
                    return {"state": "idle"}
                self.started = True
            with self.lock:
                self.running = True
            return {"state": "ready"}

    def stop(self):
        with self.lock:
            self.running = False
            self._release()
            self.measured = self.mode_at = None
            self.feedback_error = "feedback_stopped"

    def close(self):
        with self.lifecycle:
            self.stop()
            if self.started:
                self.io.close()
                self.started = False

    def _release(self, fault=None):
        self.owner = self.target = None
        self.fault = self.fault or fault
        try:
            self.io.release()
        except Exception:
            self.fault = "release_unconfirmed"
        self.state = "FAULT" if self.fault else "IDLE"

    def disconnected(self):
        with self.lock:
            self.measured = None
            self.feedback_error = "dds_unavailable"
            self._release(self.feedback_error)

    def mode_sample(self, standing, at):
        with self.lock:
            expired = self.mode_at is None or self.clock() - self.mode_at > FEEDBACK_MAX_AGE_S
            self.mode_at = at if standing and self.running else None
            if self.owner and (expired or not standing):
                self._release("interlocks_unverified")

    def observe(self, msg):
        with self.lock:
            if not self.running:
                return
            if self.owner and self.clock() - self.received > FEEDBACK_MAX_AGE_S:
                self._release("feedback_stale")
            try:
                if not 0 <= msg.header.stamp.nanosec < 10**9:
                    raise ValueError
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                names = tuple(msg.name)
                if (stamp <= self.stamp or not 0 <= self.io.now_ns() - stamp <= MAX_AGE_NS
                        or not self.io.source_ok() or len(names) != len(set(names))
                        or len(msg.position) != len(names) or not all(map(finite_number, msg.position))):
                    raise ValueError
                positions = dict(zip(names, msg.position))
                elbow = positions[ELBOW]
                if not math.isfinite(math.degrees(elbow)):
                    raise ValueError
                self.stamp, self.received = stamp, self.clock()
                self.measured, self.feedback_error = elbow, None
                self.pose = self.speed = None
                # A partial named readback can display the angle but cannot seed a command.
                if (positions.keys() == set(self.names) and len(msg.velocity) == len(names)
                        and all(map(finite_number, msg.velocity))):
                    velocity = dict(zip(names, msg.velocity))
                    self.pose = tuple(positions[key] for key in self.names)
                    self.speed = tuple(velocity[key] for key in self.names)
            except (AttributeError, TypeError, KeyError, ValueError, OverflowError):
                self.measured = None
                self.feedback_error = "feedback_invalid"
            if self.owner:
                self._check()
            if self.state == "MOVING" and self.sent_at is not None and self.stamp > self.sent_at:
                settled = (abs(self.measured - self.target[self.index]) <= TOLERANCE
                           and abs(self.speed[self.index]) <= STILL)
                self.settled = self.settled + 1 if settled else 0
                if self.settled >= SETTLE_SAMPLES:
                    self.state = "HOLDING"

    def _feedback_problem(self):
        if self.measured is None:
            return self.feedback_error
        if (not 0 <= self.clock() - self.received <= FEEDBACK_MAX_AGE_S
                or not 0 <= self.io.now_ns() - self.stamp <= MAX_AGE_NS):
            return "feedback_stale"
        if not self.io.source_ok():
            return "feedback_invalid"
        return None

    def _blocker(self):
        if not self.enabled:
            return "motion_disabled"
        if self.fault:
            return self.fault
        now = self.clock()
        if self.owner and now >= self.deadline:
            return "session_timeout"
        if self.state == "MOVING" and now >= self.motion_deadline:
            return "motion_timeout"
        if self.mode_at is None or not 0 <= now - self.mode_at <= FEEDBACK_MAX_AGE_S:
            return "interlocks_unverified"
        if self.pose is None:
            return "feedback_invalid"
        if any(not lo <= value <= hi for value, (lo, hi) in zip(self.pose, self.limits)):
            return "joint_limit"
        for i, (value, speed) in enumerate(zip(self.pose, self.speed)):
            if self.state == "MOVING" and i == self.index:
                low, high = sorted((self.origin, self.target[i]))
                if not low - TOLERANCE <= value <= high + TOLERANCE:
                    return "target_tracking_error"
                continue
            if abs(speed) > (STILL if i < self.height else 0):
                return "body_not_still"
            # Height (m) and hand units are not angular. Without a verified
            # deadband for those fields, do not continue through any change.
            if self.target and abs(value - self.target[i]) > (TOLERANCE if i < self.height else 0):
                return "non_target_motion"
        connection = self.io.command_state()
        if connection == "discovering" and self.state != "READY":
            return "interlocks_unverified"
        return connection

    def _check(self):
        self.pending = False
        try:
            self.problem = self._feedback_problem()
            blocker = self.problem or self._blocker()
        except Exception:
            self.problem = blocker = "dds_unavailable"
        if self.owner and blocker:
            if self.state == "READY" and blocker == "discovering":
                self.pending = True
                return None
            self._release(blocker)
        return blocker

    def tick(self):
        with self.lock:
            if not self.owner or self._check() or self.state != "MOVING":
                return
            try:
                self.io.publish(self.names, self.target)
                if self.sent_at is None:
                    self.sent_at = self.io.now_ns()
            except Exception:
                self._release("write_failed")

    def _status(self):
        blocker = self._check()
        joint = {
            "measured_deg": None if self.problem else math.degrees(self.measured),
            "target_deg": math.degrees(self.target[self.index]) if self.target else None,
            "limits_deg": list(map(math.degrees, self.limits[self.index])),
        }
        return dict(success=True, backend="standing_ros2", state="running" if self.running else "idle",
                    mode=REAL_CONTROL if self.enabled else REAL_READ_ONLY, control_state=self.state,
                    feedback_fresh=self.problem is None, feedback_error=self.problem,
                    joints={"right_elbow": joint}, step_range_deg=[1, 1], fault_code=self.fault,
                    busy=self.owner is not None, motion_available=self.running and not blocker,
                    motion_blocker=blocker, initial_hold_pending=self.pending,
                    measured_arrival=self.state == "HOLDING", renew_after_ms=int(LEASE_S * 1000 / 3))

    @staticmethod
    def _reject(code):
        return {"success": False, "code": code}

    def dispatch(self, action, args):
        if not isinstance(args, dict):
            return self._reject("invalid_input")
        if action == "open":
            self.start()
            return {"protocol": PROTOCOL, "html": Path(__file__).with_name("arm_jog_workbench.html").read_text()}
        if action == "start":
            return self.start()
        with self.lock:
            if action == "info":
                return self._status()
            if action == "stop" and "session_id" not in args:
                self.stop()
                return self._status()
            if not self.enabled:
                return self._reject("read_only")
            if action == "prepare":
                if self.owner:
                    return self._reject("resource_busy")
                blocker = self._check()
                if blocker:
                    return self._reject(blocker)
                try:
                    self.io.prepare()
                except Exception:
                    self._release("vendor_adapter_unavailable")
                    return self._reject(self.fault)
                self.owner, self.sequence = secrets.token_hex(16), 0
                self.deadline, self.state = self.clock() + LEASE_S, "READY"
                status = self._status()
                if not self.owner:
                    return self._reject(self.fault)
                return dict(status, session_id=self.owner)
            if not self.owner or self.owner != args.get("session_id"):
                return self._reject("invalid_session")
            if action == "stop":
                self._release()
                return self._status()
            blocker = self._check()
            if blocker or self.pending:
                return self._reject(blocker or "not_ready")
            seq = args.get("seq")
            if type(seq) is not int or seq <= self.sequence:
                return self._reject("invalid_sequence")
            if action == "jog":
                if self.state not in ("READY", "HOLDING"):
                    return self._reject("resource_busy")
                delta = args.get("delta_deg")
                if args.get("joint") != "right_elbow" or not finite_number(delta) or delta not in (-1, 1):
                    return self._reject("invalid_step")
                goal = self.measured + math.radians(delta)
                lo, hi = self.limits[self.index]
                if not lo <= goal <= hi:
                    return self._reject("joint_limit")
                target = list(self.pose)
                target[self.index] = goal
                self.origin = self.measured
                self.target, self.sent_at, self.settled = tuple(target), None, 0
                self.motion_deadline, self.state = self.clock() + LEASE_S, "MOVING"
                self.tick()
                if self.fault:
                    return self._reject(self.fault)
            elif action != "renew" or self.state == "READY":
                return self._reject("invalid_action")
            self.sequence, self.deadline = seq, self.clock() + LEASE_S
            return self._status()
