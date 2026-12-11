"""Discrete Adam Pro arm jogging against an in-memory Dry-run transport."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import secrets
from sys import float_info
import threading
import time


CARD = "adam-keyboard-teleop"
TITLE = "Adam Pro 双臂点动调试"
PROTOCOL = "motus.workbench/1"
ACTIONS = ("open", "info", "prepare", "jog", "renew", "stop", "clear_fault")
DOF = 31
PERIOD_S = 0.02
FEEDBACK_MAX_AGE_S = 0.25
LEASE_S = 3.0
# Dry-run dynamics and tolerances only. These are not Adam hardware settings.
SPEED_RAD_S = math.radians(12)
MIN_STEP_DEG, MAX_STEP_DEG = 0.1, 5.0
POSITION_TOLERANCE = math.radians(0.08)
MAX_TRACKING_ERROR = math.radians(3.0)
SETTLE_SAMPLES = 3


def validate_jog_mode(config):
    if config.get("mode", "dry_run") != "dry_run":
        raise ValueError(f"{CARD}: only mode=dry_run is supported")


def _finite(value):
    return type(value) in (float, int) and abs(value) <= float_info.max


def _approach(current, target, distance):
    return current + max(-distance, min(distance, target - current))


@dataclass(frozen=True)
class MockLowState:
    q: tuple[float, ...]
    sequence: int
    received_at: float
    timestamp_ms: int
    developer_mode: bool = True
    encoder_fault: bool = False
    actuator_fault: bool = False


class MockJogDDS:
    """In-memory feedback and full-body publisher. No DDS types or sockets."""

    def __init__(self, positions):
        self._lock = threading.Lock()
        self._owner = None
        self._command = None
        self.positions = tuple(positions)
        self.feedback = None

    def acquire(self, owner):
        with self._lock:
            if self._owner is not None:
                return False
            self._owner = owner
            return True

    def owns(self, owner):
        with self._lock:
            return self._owner == owner

    def release(self, owner):
        with self._lock:
            if self._owner == owner:
                self._command = self._owner = None

    def write(self, owner, positions):
        with self._lock:
            if self._owner != owner:
                return False
            self._command = positions
            return True

    def sample(self, now, dt):
        with self._lock:
            if self._command is not None:
                self.positions = tuple(
                    _approach(q, target, SPEED_RAD_S * dt)
                    for q, target in zip(self.positions, self._command)
                )
            sequence = 1 if self.feedback is None else self.feedback.sequence + 1
            self.feedback = MockLowState(self.positions, sequence, now, time.time_ns() // 1_000_000)
            return self.feedback


@dataclass
class _Move:
    joint: str
    index: int
    command: tuple[float, ...]
    target_rad: float
    deadline: float
    feedback_sequence: int
    settled_samples: int = 0


class ArmJogPlugin:
    def __init__(self, config, joint_order, arm_controls, *, mock=None, clock=time.monotonic):
        validate_jog_mode(config)
        self._joints = {
            key: (label, joint_order.index(name), math.radians(lo), math.radians(hi))
            for key, (label, name, lo, hi) in arm_controls.items()
        }
        middle = [0.0] * DOF
        for _, index, lo, hi in self._joints.values():
            middle[index] = (lo + hi) / 2
        self._mock = MockJogDDS(middle) if mock is None else mock
        self._clock = clock
        self._lock = threading.Lock()
        self._lifecycle = threading.Lock()
        self._shutdown = threading.Event()
        self._thread = None
        self._enabled = False
        self._state = "IDLE"
        self._owner = None
        self._deadline = None
        self._sequence = 0
        self._feedback = None
        self._fault_code = None
        self._reason = None
        self._move = None
        self._last_tick = None

    def get_tool(self):
        return {
            "name": CARD, "type": "actuator", "description": f"{TITLE}（Dry-run）",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string", "enum": [*ACTIONS, "start"],
                        "oneOf": [{"const": action, "title": f"打开{TITLE}" if action == "open" else action}
                                  for action in (*ACTIONS, "start")],
                    },
                    "instance_id": {"type": "string"},
                    "session_id": {"type": "string"},
                    "seq": {"type": "integer", "minimum": 1},
                    "joint": {"type": "string", "enum": list(self._joints)},
                    "delta_deg": {"type": "number"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {"open": {"params": []}},
                "x-workbench": {"protocol": PROTOCOL, "entry": "open", "title": TITLE,
                                "actions": list(ACTIONS)},
            },
        }

    def start(self):
        with self._lifecycle, self._lock:
            if not self._enabled:
                self._feedback = self._last_tick = None
            self._enabled = True
            if self._thread is None:
                self._shutdown.clear()
                self._thread = threading.Thread(target=self._run, name="adam_arm_jog_mock", daemon=True)
                self._thread.start()
            return {"state": "running"}

    def stop(self):
        with self._lifecycle:
            with self._lock:
                self._enabled = False
                self._stop_session("driver_stopped")
                if self._state == "STOPPING":
                    self._state = "IDLE"
                self._shutdown.set()
            if self._thread is not None:
                self._thread.join()
                self._thread = None

    def _run(self):
        while not self._shutdown.wait(PERIOD_S):
            self.tick()

    def _release(self):
        if self._owner is not None:
            self._mock.release(self._owner)
        self._owner = self._deadline = self._move = None

    def _stop_session(self, reason):
        if self._owner is not None:
            self._release()
            self._state, self._reason = "STOPPING", reason

    def _fault(self, code):
        self._release()
        self._state, self._fault_code, self._reason = "FAULT", code, code

    def _feedback_problem(self, sample, now):
        if sample is None:
            return "feedback_missing"
        if not self._complete(sample):
            return "feedback_invalid"
        if not _finite(sample.received_at) or not 0 <= now - sample.received_at <= FEEDBACK_MAX_AGE_S:
            return "feedback_stale"
        if sample.encoder_fault:
            return "encoder_fault"
        if sample.actuator_fault:
            return "actuator_fault"
        if not sample.developer_mode:
            return "mode_not_ready"
        return None

    @staticmethod
    def _complete(sample):
        return sample is not None and len(sample.q) == DOF and all(
            _finite(q) and math.isfinite(math.degrees(q)) for q in sample.q
        )

    def tick(self):
        with self._lock:
            now = self._clock()
            dt = 0.0 if self._last_tick is None else min(PERIOD_S, max(0.0, now - self._last_tick))
            self._last_tick = now
            if self._state == "STOPPING":
                self._state = "IDLE"
            self._check_session(now)
            try:
                sample = self._mock.sample(now, dt)
            except Exception:
                sample = None
            previous = self._feedback
            # A replay cannot refresh the last accepted sample's reception time.
            if (previous is None or self._feedback_problem(sample, now)
                    or sample.sequence > previous.sequence):
                self._feedback = sample
            self._check_session(now)
            if self._state == "MOVING":
                self._advance_move(now, dt)

    def _check_session(self, now):
        if self._owner is None:
            return
        if not self._mock.owns(self._owner):
            self._fault("authority_lost")
            return
        problem = self._feedback_problem(self._feedback, now)
        if problem:
            self._fault(problem)
        elif now >= self._deadline:
            self._stop_session("session_timeout")

    def _advance_move(self, now, dt):
        move, sample = self._move, self._feedback
        if now >= move.deadline:
            self._fault("motion_timeout")
            return
        if any(abs(actual - sent) > MAX_TRACKING_ERROR for actual, sent in zip(sample.q, move.command)):
            self._fault("tracking_error")
            return
        sent = move.command[move.index]
        if sent == move.target_rad:
            if sample.sequence > move.feedback_sequence:
                move.feedback_sequence = sample.sequence
                if abs(sample.q[move.index] - move.target_rad) <= POSITION_TOLERANCE:
                    move.settled_samples += 1
                else:
                    move.settled_samples = 0
                if move.settled_samples >= SETTLE_SAMPLES:
                    self._state, self._reason = "HOLDING", "measured_target_reached"
            return
        position = _approach(sent, move.target_rad, SPEED_RAD_S * dt)
        if abs(position - move.target_rad) < 1e-12:
            position = move.target_rad
        command = move.command[:move.index] + (position,) + move.command[move.index + 1:]
        if position == sent:
            return
        try:
            written = self._mock.write(self._owner, command)
        except Exception:
            written = False
        if written is not True:
            self._fault("write_failed")
            return
        move.command = command
        move.feedback_sequence = sample.sequence

    def _status(self, now):
        sample = self._feedback
        is_complete = self._complete(sample)
        problem = self._feedback_problem(sample, now)
        joints = {
            key: {
                "label": label, "index": index,
                "measured_deg": math.degrees(sample.q[index]) if is_complete else None,
                "target_deg": math.degrees(self._move.target_rad) if self._move and self._move.joint == key else None,
                "dry_run_limits_deg": [round(math.degrees(lo), 4), round(math.degrees(hi), 4)],
            }
            for key, (label, index, lo, hi) in self._joints.items()
        }
        state = "running" if self._enabled else "idle"
        if self._state in ("FAULT", "STOPPING"):
            state = {"FAULT": "error", "STOPPING": "stopping"}[self._state]
        return {
            "success": True, "state": state, "control_state": self._state,
            "mode": "dry_run", "busy": self._owner is not None or self._state == "STOPPING",
            "feedback_fresh": problem is None, "feedback_error": problem,
            "feedback_timestamp_ms": sample.timestamp_ms if is_complete else None,
            "fault_code": self._fault_code, "reason": self._reason, "joints": joints,
            "step_range_deg": [MIN_STEP_DEG, MAX_STEP_DEG],
        }

    @staticmethod
    def _reject(code):
        return {"success": False, "code": code}

    def dispatch(self, action, args):
        if action == "open":
            html = Path(__file__).with_name("arm_jog_workbench.html").read_text(encoding="utf-8")
            return {"protocol": PROTOCOL, "html": html}
        if action == "start":
            return self.start()
        with self._lock:
            now = self._clock()
            self._check_session(now)
            if action == "info":
                return self._status(now)
            if action == "prepare":
                return self._prepare(now)
            if action == "clear_fault":
                if self._state != "FAULT":
                    return self._reject("no_fault")
                problem = self._feedback_problem(self._feedback, now)
                if problem:
                    return self._reject(problem)
                self._state, self._fault_code, self._reason = "IDLE", None, None
                return self._status(now)
            if action == "stop" and "session_id" not in args:
                self._enabled = False
                self._stop_session("card_stopped")
                status = self._status(now)
                return {**status, "state": "stopping" if self._state == "STOPPING" else "idle"}
            if action not in ("jog", "renew", "stop"):
                return self._reject("invalid_action")
            if self._owner is None or args.get("session_id") != self._owner:
                return self._reject("invalid_session")
            if action == "jog":
                return self._jog(args, now)
            if action == "stop":
                self._stop_session("operator_stop")
            else:
                self._deadline = now + LEASE_S
            return self._status(now)

    def _prepare(self, now):
        if not self._enabled or self._state != "IDLE":
            return self._reject("not_idle")
        problem = self._feedback_problem(self._feedback, now)
        if problem:
            self._fault(problem)
            return self._reject(problem)
        owner = secrets.token_hex(16)
        if not self._mock.acquire(owner):
            self._fault("resource_busy")
            return self._reject("resource_busy")
        self._owner, self._deadline, self._sequence = owner, now + LEASE_S, 0
        self._state, self._reason = "READY", None
        return {**self._status(now), "session_id": owner}

    def _jog(self, args, now):
        if self._state not in ("READY", "HOLDING"):
            return self._reject("not_ready")
        seq, joint, delta = args.get("seq"), args.get("joint"), args.get("delta_deg")
        if type(seq) is not int or seq <= self._sequence:
            return self._reject("stale_request")
        if not isinstance(joint, str) or joint not in self._joints or not _finite(delta):
            return self._reject("invalid_input")
        if not MIN_STEP_DEG <= abs(delta) <= MAX_STEP_DEG:
            return self._reject("step_out_of_range")
        _, index, lo, hi = self._joints[joint]
        sample = self._feedback
        current = sample.q[index]
        target = current + math.radians(delta)
        if not lo <= current <= hi or target < lo - 1e-12 or target > hi + 1e-12:
            return self._reject("joint_limit")
        target = min(hi, max(lo, target))
        deadline = now + abs(target - current) / SPEED_RAD_S + 1.0
        self._move = _Move(joint, index, sample.q, target, deadline, sample.sequence)
        self._sequence, self._deadline = seq, now + LEASE_S
        self._state, self._reason = "MOVING", None
        return self._status(now)
