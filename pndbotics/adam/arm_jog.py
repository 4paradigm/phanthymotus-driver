"""Adam Pro right elbow workbench and offline jog simulator."""

from __future__ import annotations

from dataclasses import dataclass, fields
import math
from pathlib import Path
import secrets
import threading
import time

from arm_jog_controller import JogActuator, MotionPolicy
from arm_jog_feedback import (
    DOF, FeedbackReadError, FeedbackSource, JointFeedback, LowStateFeedback,
    complete_positions, finite_number as _finite, uint32_advanced,
)
from arm_jog_motion import arm_indices
from arm_jog_real import RealJogSession, VendorJogBackend
from arm_jog_sdk import OfficialArmJogBackend


CARD = "adam-keyboard-teleop"
TITLE = "Adam Pro 右肘点动"
PROTOCOL = "motus.workbench/1"
ACTIONS = ("open", "info", "prepare", "jog", "renew", "stop", "clear_fault")
READ_ONLY_ACTIONS = ("open", "info", "stop")
REAL_ACTIONS = ("open", "info", "prepare", "jog", "renew", "stop")
AUTO = "auto"
DRY_RUN = "dry_run"
REAL_READ_ONLY = "real_read_only"
REAL_CONTROL = "real_control"
PERIOD_S = 0.02
FEEDBACK_MAX_AGE_S = 0.25
LEASE_S = 3.0
# Dry-run dynamics and tolerances only. These are not Adam hardware settings.
SPEED_RAD_S = math.radians(12)
MIN_STEP_DEG, MAX_STEP_DEG = 0.1, 5.0
POSITION_TOLERANCE = math.radians(0.08)
MAX_TRACKING_ERROR = math.radians(3.0)
SETTLE_SAMPLES = 3


def validate_jog_mode(config, *, variant="pro"):
    mode = config.get("mode", DRY_RUN)
    if mode in (AUTO, REAL_CONTROL) and type(config.get("enable_real_motion", False)) is not bool:
        raise ValueError(f"{CARD}: enable_real_motion must be boolean")
    if mode == AUTO:
        mode = REAL_CONTROL if config.get("enable_real_motion") else REAL_READ_ONLY
    if mode not in (DRY_RUN, REAL_READ_ONLY, REAL_CONTROL):
        raise ValueError(f"{CARD}: only mode=dry_run, auto, real_read_only or real_control is supported")
    if mode != DRY_RUN and str(variant).lower() != "pro":
        raise ValueError(f"{CARD}: {mode} requires Adam Pro's 31-joint layout")
    return mode


def configured_jog_mode(config):
    """Validate the workbench profile before any transport is started."""
    plugins = config.get("plugins", {})
    jog = plugins.get("arm_jog", {})
    if not jog.get("enabled", False):
        return None
    mode = validate_jog_mode(jog, variant=config.get("variant", "sp"))
    # In the normal bundle the card is a subscriber alongside arm_control.
    # An explicitly isolated profile or any motion backend still needs sole use.
    if mode == REAL_CONTROL or jog.get("mode") == REAL_READ_ONLY:
        motion_defaults = {"arm": True, "hand": True, "loco": True,
                           "motion": False, "tracking_motion": False}
        enabled = [name for name, default in motion_defaults.items()
                   if plugins.get(name, {}).get("enabled", default)]
        if enabled:
            raise ValueError(f"{CARD}: {mode} requires disabling motion plugins: {', '.join(enabled)}")
    return mode


def _real_config_diagnostics(config):
    """Report configuration completeness without loading or starting the adapter."""
    sdk = config.get("official_sdk")
    sdk = sdk if isinstance(sdk, dict) else {}
    policy = sdk.get("motion_policy")
    policy = policy if isinstance(policy, dict) else {}
    required = [field.name for field in fields(MotionPolicy) if field.name != "command_speed_rad_s"]
    missing_policy = [name for name in required if policy.get(name) is None or policy.get(name) == ""]
    limits = policy.get("limits_rad")
    incomplete_limits = []
    if isinstance(limits, (list, tuple)) and len(limits) == DOF:
        incomplete_limits = [
            index for index, bounds in enumerate(limits)
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 2
            or any(bound is None or bound == "" for bound in bounds)
        ]
    elif "limits_rad" not in missing_policy:
        missing_policy.append("limits_rad")

    missing_sdk = [f"official_sdk.{name}" for name in ("official_config", "approval_file", "lease_s")
                   if sdk.get(name) is None or sdk.get(name) == ""]
    return {
        "real_motion_enabled": config.get("enable_real_motion", False),
        "motion_policy": "incomplete" if missing_policy or incomplete_limits else "complete",
        "missing_parameters": missing_sdk + [f"motion_policy.{name}" for name in missing_policy],
        "incomplete_joint_limits": incomplete_limits,
    }


def _approach(current, target, distance):
    return current + max(-distance, min(distance, target - current))


@dataclass(frozen=True)
class MockLowState(JointFeedback):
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
    PREFIX = CARD

    def __init__(self, config, joint_order, arm_controls, *, mock=None, lowstate_subscriber=None,
                 variant="pro", clock=time.monotonic, vendor_backend: VendorJogBackend | None = None):
        self._mode = validate_jog_mode(config, variant=variant)
        self._real = None
        self._real_blocker = None
        if self._mode == REAL_CONTROL:
            self._configured_readiness = _real_config_diagnostics(config)
            elbow = arm_controls["right_elbow"]
            if elbow[1] != "elbow_Right" or arm_indices(joint_order)[elbow[1]] != 27:
                raise ValueError(f"{CARD}: invalid Adam Pro right elbow mapping")
            arm_controls = {"right_elbow": elbow}
            if not config.get("enable_real_motion", False):
                self._real_blocker = "motion_disabled"
            else:
                sdk_config = config.get("official_sdk")
                if vendor_backend is None and sdk_config is not None:
                    vendor_backend = OfficialArmJogBackend(sdk_config, joint_order, clock=clock)
                if vendor_backend is None:
                    self._real_blocker = "vendor_adapter_unavailable"
                else:
                    policy = vendor_backend.motion_policy
                    # An unchanged elbow must not qualify as arrival for a 1° step.
                    if not policy.arrival_position_rad < math.radians(1) <= policy.max_step_rad:
                        self._real_blocker = "one_degree_unsupported"
                    else:
                        self._real = RealJogSession(joint_order, vendor_backend, clock=clock)
        self._joints = {
            key: (label, joint_order.index(name), math.radians(lo), math.radians(hi))
            for key, (label, name, lo, hi) in arm_controls.items()
        }
        self._actuator: JogActuator | None = None
        self._feedback_source: FeedbackSource
        if self._mode != DRY_RUN:
            self._feedback_source = LowStateFeedback(lowstate_subscriber, clock=clock)
        else:
            if mock is None:
                middle = [0.0] * DOF
                for _, index, lo, hi in self._joints.values():
                    middle[index] = (lo + hi) / 2
                mock = MockJogDDS(middle)
            self._feedback_source = self._actuator = mock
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
        self._real_feedback_error = None
        self._read_epoch = 0
        self._fault_code = None
        self._reason = None
        self._move = None
        self._last_tick = None

    def get_tool(self):
        actions = ACTIONS if self._mode == DRY_RUN else REAL_ACTIONS if self._real else READ_ONLY_ACTIONS
        params = {
            "open": {"params": [], "description": "打开右肘点动卡片"},
            "start": {"params": [], "description": "启动反馈读取"},
            "info": {"params": [], "description": "读取反馈和点动状态"},
            "prepare": {"params": [], "description": "检查联锁并申请控制会话"},
            "jog": {"params": ["session_id", "seq", "joint", "delta_deg"],
                    "description": "按当前实测角度点动右肘 1°" if self._real else "模拟相对点动"},
            "renew": {"params": ["session_id", "seq"] if self._real else ["session_id"],
                      "description": "维持当前会话"},
            "stop": {"params": ["session_id"] if "prepare" in actions else [],
                     "description": "停止指定会话，省略会话时停止卡片"},
            "clear_fault": {"params": [], "description": "清除模拟故障"},
        }
        description = {DRY_RUN: "Dry-run", REAL_READ_ONLY: "Real read-only", REAL_CONTROL: "Real control"}[self._mode]
        return {
            "name": CARD, "type": "actuator",
            "description": f"{TITLE}（{description}）",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string", "enum": [*actions, "start"],
                        "oneOf": [{"const": action, "title": f"打开{TITLE}" if action == "open" else action}
                                  for action in (*actions, "start")],
                    },
                    "instance_id": {"type": "string"},
                    "session_id": {"type": "string"},
                    "seq": {"type": "integer", "minimum": 1},
                    "joint": {"type": "string", "enum": list(self._joints)},
                    "delta_deg": {"type": "number", "enum": [-1, 1]} if self._real else {"type": "number"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {key: params[key] for key in (*actions, "start")},
                "x-workbench": {"protocol": PROTOCOL, "entry": "open", "title": TITLE,
                                "actions": list(actions)},
            },
        }

    def start(self):
        with self._lifecycle, self._lock:
            if not self._enabled:
                if self._mode == DRY_RUN:
                    self._feedback = self._last_tick = None
                else:
                    # Retain the last tick across a reopen. A replay is not fresh.
                    self._real_feedback_error = "feedback_missing"
            self._enabled = True
            if self._thread is None:
                self._shutdown.clear()
                self._thread = threading.Thread(target=self._run, name="adam_arm_jog", daemon=True)
                self._thread.start()
            return {"state": "ready"}

    def stop(self):
        with self._lifecycle:
            with self._lock:
                self._enabled = False
                self._read_epoch += 1
                self._stop_session("driver_stopped")
                if self._state == "STOPPING":
                    self._state = "IDLE"
                if self._real is not None:
                    self._real.stop("driver_stopped")
                    backend = self._real.backend
                    if isinstance(backend, OfficialArmJogBackend) and not backend.shutdown():
                        self._real.motion.mark_release_timeout()
            self._shutdown.set()
            if self._thread is not None:
                self._thread.join()
                self._thread = None

    def _run(self):
        period = self._real.period_s if self._real is not None else PERIOD_S
        wait = period
        while not self._shutdown.wait(wait):
            started = self._clock()
            self.tick()
            if self._real is not None:
                wait = max(0.0, period - (self._clock() - started))

    def _release(self):
        if self._owner is not None:
            self._actuator.release(self._owner)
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
        if not complete_positions(sample.q):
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

    def tick(self):
        if self._mode != DRY_RUN:
            self._read_lowstate()
            return
        with self._lock:
            now = self._clock()
            dt = 0.0 if self._last_tick is None else min(PERIOD_S, max(0.0, now - self._last_tick))
            self._last_tick = now
            if self._state == "STOPPING":
                self._state = "IDLE"
            self._check_session(now)
            try:
                sample = self._feedback_source.sample(now, dt)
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

    def _read_lowstate(self):
        with self._lock:
            polling_release = self._real is not None and self._real.motion.release_pending
            if not self._enabled and not polling_release:
                if self._real is not None:
                    self._real.tick(None)
                return
            epoch = self._read_epoch
        # An SDK read must not block MCP info or lifecycle stop.
        try:
            sample = self._feedback_source.sample(self._clock(), 0.0)
            error = None
        except FeedbackReadError as exc:
            sample = None
            error = str(exc)
        with self._lock:
            polling_release = self._real is not None and self._real.motion.release_pending
            if epoch != self._read_epoch or (not self._enabled and not polling_release):
                return
            if error:
                self._real_feedback_error = error
            previous = self._feedback
            # A replay cannot extend freshness. An ambiguous device reset needs a restart.
            if sample is not None and (previous is None or uint32_advanced(sample.sequence, previous.sequence)):
                self._feedback = sample
                self._real_feedback_error = None
            if self._real is not None:
                self._real.tick(self._feedback, self._native_feedback_problem(self._clock(), polling_release))

    def _check_session(self, now):
        if self._owner is None:
            return
        if not self._actuator.owns(self._owner):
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
            written = self._actuator.write(self._owner, command)
        except Exception:
            written = False
        if written is not True:
            self._fault("write_failed")
            return
        move.command = command
        move.feedback_sequence = sample.sequence

    def _native_feedback_problem(self, now, polling_release=False):
        if not self._enabled and not polling_release:
            return "feedback_stopped"
        if self._real_feedback_error:
            return self._real_feedback_error
        sample = self._feedback
        if sample is None:
            return "feedback_missing"
        max_age = self._real.motion.policy.feedback_age_s if self._real else FEEDBACK_MAX_AGE_S
        if not 0 <= now - sample.received_at <= max_age:
            return "feedback_stale"
        return None

    def _status(self, now):
        sample = self._feedback
        native = self._mode != DRY_RUN
        is_complete = sample is not None and complete_positions(sample.q)
        problem = self._native_feedback_problem(now) if native else self._feedback_problem(sample, now)
        joints = {
            key: {
                "label": label, "index": index,
                "measured_deg": math.degrees(sample.q[index])
                if is_complete and (not native or not problem) else None,
                "target_deg": math.degrees(self._move.target_rad) if self._move and self._move.joint == key else None,
                "dry_run_limits_deg": [round(math.degrees(lo), 4), round(math.degrees(hi), 4)],
            }
            for key, (label, index, lo, hi) in self._joints.items()
        }
        state = "running" if self._enabled else "idle"
        if self._state in ("FAULT", "STOPPING"):
            state = {"FAULT": "error", "STOPPING": "stopping"}[self._state]
        status = {
            "success": True, "state": state,
            "control_state": "READ_ONLY" if native else self._state,
            "mode": self._mode, "busy": self._owner is not None or self._state == "STOPPING",
            "feedback_fresh": problem is None, "feedback_error": problem,
            "feedback_timestamp_ms": sample.timestamp_ms if is_complete else None,
            "fault_code": self._fault_code, "reason": self._reason, "joints": joints,
            "step_range_deg": [MIN_STEP_DEG, MAX_STEP_DEG],
        }
        if native:
            status.update(
                feedback_source="rt/lowstate", control_authority="unverified",
                device_fault_status="unknown",
                feedback_age_ms=round((now - sample.received_at) * 1000, 1)
                if sample is not None and now >= sample.received_at else None,
                lowstate_tick=sample.sequence if is_complete else None,
                lowstate_mode_pr=sample.mode_pr if not problem else None,
            )
            for joint in joints.values():
                index = joint["index"]
                joint["motor_mode"] = sample.motor_modes[index] if not problem else None
                joint["motor_state"] = sample.motor_states[index] if not problem else None
                joint["q_rad"] = sample.q[index] if not problem else None
                joint["dq_rad_s"] = sample.dq[index] if not problem else None
                joint["ddq_rad_s2"] = sample.ddq[index] if not problem else None
                joint["tau_est_nm"] = sample.tau_est[index] if not problem else None
        if self._mode == REAL_CONTROL:
            self._real_status(status)
        return status

    def _real_status(self, status):
        readiness = {
            **self._configured_readiness,
            "sdk_adapter_initialized": self._real is not None,
            "site_authorized": None,
        }
        status.update(motion_available=self._real is not None, motion_blocker=self._real_blocker,
                      control_state="BLOCKED", step_range_deg=None, motion_readiness=readiness)
        for joint in status["joints"].values():
            del joint["dry_run_limits_deg"]
        if self._real is None:
            return
        readiness.update(motion_policy="validated", missing_parameters=[], incomplete_joint_limits=[])
        motion = self._real.motion
        status.update(
            control_state=motion.state, busy=motion.owner is not None,
            state={"FAULT": "error", "STOPPING": "stopping"}.get(motion.state, status["state"]),
            fault_code=motion.fault or motion.release_error, release_error=motion.release_error,
            control_authority="release_pending" if motion.release_pending else
                              "released" if motion.released else "session_active" if motion.owner else "unverified",
            command_generated=motion.command_generated, measured_arrival=motion.measured_arrival,
            holding=motion.state == "HOLDING", control_released=motion.released,
            initial_hold_pending=motion.state == "READY" and motion.initial_hold_pending,
            step_range_deg=[0, math.degrees(motion.policy.max_step_rad)],
            renew_after_ms=self._real.backend.lease_s * 1000 / 3,
        )
        if isinstance(self._real.backend, OfficialArmJogBackend):
            backend = self._real.backend
            authorized = backend.authorized
            readiness.update(site_authorized=authorized, sdk_publisher_initialized=backend.publisher_initialized)
            status.update(
                motion_available=authorized,
                motion_blocker=None if authorized else "site_authorization_pending",
                approval_instance=backend.approval_instance, handoff_state=backend.handoff_state,
                release_confirmation_source="site_operator",
            )
        elbow = status["joints"]["right_elbow"]
        bounds = motion.policy.limits_rad[elbow["index"]]
        elbow["limits_deg"] = [math.degrees(bound) for bound in bounds]
        if motion.plan and motion.owner and not motion.release_pending:
            elbow["target_deg"] = math.degrees(motion.plan.target)

    @staticmethod
    def _reject(code):
        return {"success": False, "code": code}

    def dispatch(self, action, args):
        if action == "open":
            # Canvas stop pauses the reader. Reopening may resume telemetry only.
            if self._mode != DRY_RUN:
                self.start()
            html = Path(__file__).with_name("arm_jog_workbench.html").read_text(encoding="utf-8")
            return {"protocol": PROTOCOL, "html": html}
        if action == "start":
            return self.start()
        with self._lock:
            now = self._clock()
            if self._mode == REAL_CONTROL:
                return self._dispatch_real(action, args, now)
            if self._mode == REAL_READ_ONLY:
                if action == "stop" and "session_id" not in args:
                    self._enabled = False
                    self._read_epoch += 1
                elif action != "info":
                    return self._reject("read_only")
                return self._status(now)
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

    def _dispatch_real(self, action, args, now):
        if not isinstance(args, dict):
            return self._reject("invalid_input")
        if action == "info":
            return self._status(now)
        if action == "stop" and "session_id" not in args:
            self._enabled = False
            self._read_epoch += 1
            if self._real is not None:
                self._real.stop()
            return self._status(now)
        if self._real is None:
            return self._reject(self._real_blocker)
        if (action == "prepare" and isinstance(self._real.backend, OfficialArmJogBackend)
                and not self._real.backend.authorized):
            return self._reject("site_authorization_pending")
        if not self._enabled and action != "stop":
            return self._reject("feedback_stopped")
        error = self._real.dispatch(action, args, self._feedback, self._native_feedback_problem(now))
        if error:
            return self._reject(error)
        status = self._status(self._clock())
        if action == "prepare":
            status["session_id"] = self._real.session_id
        return status

    def _prepare(self, now):
        if not self._enabled or self._state != "IDLE":
            return self._reject("not_idle")
        problem = self._feedback_problem(self._feedback, now)
        if problem:
            self._fault(problem)
            return self._reject(problem)
        owner = secrets.token_hex(16)
        if not self._actuator.acquire(owner):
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
