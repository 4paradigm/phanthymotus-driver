"""Single-owner OFFLINE reference executor. No ROS, SDK or hardware backend.

The bus stores simulated JointState-shaped frames only. All gates are synthetic
inputs in this stage; neither local ownership nor a recorded frame proves robot
authority, physical hold or physical stop.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import hashlib
import math
import secrets
import threading
import time
import xml.etree.ElementTree as ET

from common.teleop_contract import MAX_INPUT_AGE_NS
from .teleop_kinematics import MODEL, MODEL_SHA256, JOINT_NAMES, POSITION_LIMITS, finite_vector
from .teleop_session import IK_BUDGET_NS, TRACKING_FEEDBACK_AGE_NS, IntentToken
from .teleop_trace import TimingTrace


@dataclass(frozen=True)
class ExecutionContext:
    token: IntentToken
    joints: tuple
    feedback_ns: int
    feedback_epoch: int
    mode: str | None
    estop: bool | None
    controller_free: bool | None
    engaged: bool


@dataclass(frozen=True)
class OfflineTarget:
    token: IntentToken
    joints: tuple
    deadline_ns: int
    feedback_epoch: int
    model_sha256: str

    @classmethod
    def from_result(cls, result):
        if (result.get("accepted") is not True or result.get("offline") is not True
                or result.get("output_active") is not False):
            raise ValueError("accepted_offline_result_required")
        return cls(result["token"], tuple(result["joints"]), result["deadline_ns"],
                   result["feedback_epoch"], result["model_sha256"])


@dataclass(frozen=True)
class ReferenceFrame:
    names: tuple
    positions: tuple
    velocities: tuple
    efforts: tuple
    source_sequence: int
    emitted_ns: int
    deadline_ns: int
    offline: bool = True


class OfflineBus:
    """One simulated arm resource shared by local executor instances only."""

    def __init__(self):
        self.offline = True
        self.lock = threading.RLock()
        self.frames = deque(maxlen=4096)
        self._owner = None

    def claim(self):
        with self.lock:
            if self._owner is not None:
                raise ValueError("offline_resource_busy")
            self._owner = secrets.token_hex(16)
            return self._owner

    def record(self, owner, frame):
        with self.lock:
            if owner != self._owner or owner is None:
                raise ValueError("offline_lease_revoked")
            self.frames.append(frame)

    def release(self, owner):
        with self.lock:
            if self._owner == owner:
                self._owner = None


class OfflineExecutor:
    PERIOD_NS = 10_000_000
    MAX_GAP_NS = 30_000_000
    FEEDBACK_AGE_NS = TRACKING_FEEDBACK_AGE_NS
    INPUT_AGE_NS = MAX_INPUT_AGE_NS
    FIRST_TARGET_WAIT_NS = IK_BUDGET_NS

    def __init__(self, bus, *, clock=time.monotonic_ns, velocity=.5, smoothing_sec=.12,
                 gap_policy="halt", trace=None):
        from .teleop_output import RobotReferenceBus
        if not isinstance(bus, (OfflineBus, RobotReferenceBus)):
            raise ValueError("reference_bus_required")
        # "halt": a >30 ms gap stops the stream (reserved for later live use,
        # pending vendor stop semantics). "record": preview only; the gap is
        # counted and the next frame still uses dt <= 20 ms, never a catch-up.
        if gap_policy not in ("halt", "record"):
            raise ValueError("invalid_gap_policy")
        self.gap_policy = gap_policy
        if not bus.offline and gap_policy != "halt":
            raise ValueError("record_gap_policy_is_preview_only")
        if type(velocity) not in (int, float) or not 0 < velocity <= 4.:
            raise ValueError("invalid_reference_velocity")
        if (type(smoothing_sec) not in (int, float) or not math.isfinite(smoothing_sec)
                or not 0 < smoothing_sec <= 1.):
            raise ValueError("invalid_smoothing_time")
        raw = MODEL.read_bytes()
        if hashlib.sha256(raw).hexdigest() != MODEL_SHA256:
            raise ValueError("a3_model_hash_mismatch")
        joints = {j.get("name"): j for j in ET.fromstring(raw).findall("joint")}
        self.limits = tuple((max(lo, float(joints[name].find("limit").get("lower"))),
                             min(hi, float(joints[name].find("limit").get("upper"))))
                            for name, (lo, hi) in zip(JOINT_NAMES, POSITION_LIMITS))
        self.bus, self.clock = bus, clock
        self.capture = None
        self.trace = trace or TimingTrace(clock=clock)
        self.velocity, self.smoothing_sec = velocity, smoothing_sec
        self.lock = threading.RLock()
        self.context = self.target = self.lease = None
        self.reference = self.last_emit_ns = self.next_due_ns = None
        self.state, self.reason = "idle", "not_armed"
        self.retired_key = None
        self.closed = False
        self.sent_count = self.missed_periods = 0
        self.max_gap_ns = 0
        self.max_lateness_ns = 0
        # Gap distribution after the first emitted frame: >30, >50, >100 ms.
        self.gap_counts = {"over_30ms": 0, "over_50ms": 0, "over_100ms": 0}
        self.has_emitted = False
        self.armed_ns = None
        self.first_fault = None
        self.last_target_install = None
        self.holding_reference = False
        self._thread = None
        self._quit = threading.Event()

    @staticmethod
    def _key(context):
        token = context.token
        return (token.session_epoch, token.generation, token.mapping_epoch,
                token.identity, context.feedback_epoch)

    def _joints(self, values):
        values = finite_vector(values, 14, "reference_joints")
        if any(not lo <= q <= hi for q, (lo, hi) in zip(values, self.limits)):
            raise ValueError("reference_joint_limit")
        return values

    @staticmethod
    def _integer(value):
        return type(value) is int and value >= 0

    def _check_context(self, context, now):
        if not isinstance(context, ExecutionContext) or not isinstance(context.token, IntentToken):
            raise ValueError("execution_context_required")
        token = context.token
        if (not all(self._integer(n) for n in (context.feedback_ns, context.feedback_epoch,
                token.received_ns, token.sequence, token.generation, token.mapping_epoch))
                or not isinstance(token.session_epoch, str) or not token.session_epoch
                or not isinstance(token.identity, tuple) or len(token.identity) != 4):
            raise ValueError("invalid_execution_metadata")
        if (any(not isinstance(s, str) or not s for s in token.identity[:2])
                or any(not self._integer(n) for n in token.identity[2:])):
            raise ValueError("invalid_execution_metadata")
        if context.engaged is not True:
            raise ValueError("operator_not_engaged")
        if context.mode != "MOTION" or context.estop is not False or context.controller_free is not True:
            raise ValueError("execution_conditions_unavailable")
        if not 0 <= now-token.received_ns <= self.INPUT_AGE_NS:
            raise ValueError("executor_input_stale")
        if not 0 <= now-context.feedback_ns <= self.FEEDBACK_AGE_NS:
            raise ValueError("executor_feedback_stale")
        return self._joints(context.joints)

    def arm(self, context):
        with self.lock:
            if self.closed:
                raise ValueError("executor_closed")
            if self.lease is not None:
                raise ValueError("executor_already_armed")
            now = self.clock()
            measured = self._check_context(context, now)
            if self._key(context) == self.retired_key:
                raise ValueError("new_operator_generation_required")
            self.lease = self.bus.claim()
            self.context = replace(context, joints=measured)
            self.target = None
            self.reference = measured
            self.last_emit_ns = now
            self.armed_ns = now
            self.has_emitted = False
            self.holding_reference = False
            self.first_fault = None
            self.next_due_ns = now+self.PERIOD_NS
            self.state, self.reason = "armed", "waiting_target"
            self.trace.event("executor_armed", generation=context.token.generation,
                             sequence=context.token.sequence)

    def _halt(self, reason, state="hold", *, pause_capture=False):
        if state == "fault" and self.first_fault is None:
            now = self.clock()
            self.first_fault = {"reason": reason, "at_ns": now,
                "sent_count": self.sent_count,
                "gap_ms": (now-self.last_emit_ns)/1e6 if self.last_emit_ns is not None else None,
                "target_sequence": self.target.token.sequence if self.target else None,
                "target_remaining_ms": (self.target.deadline_ns-now)/1e6 if self.target else None,
                "input_age_ms": (now-self.context.token.received_ns)/1e6 if self.context else None,
                "feedback_age_ms": (now-self.context.feedback_ns)/1e6 if self.context else None,
                "last_target_install": self.last_target_install}
            self.trace.event("executor_fault", reason=reason,
                sequence=self.target.token.sequence if self.target else None,
                target_remaining_ms=self.first_fault["target_remaining_ms"])
            self.trace.freeze(reason, executor=self.first_fault)
        if self.context:
            self.retired_key = self._key(self.context)
        try:
            self.bus.release(self.lease)
        except Exception:
            if self.capture is not None:
                self.capture.finish("arm_stop_unconfirmed")
            self.target = self.next_due_ns = None
            self.state, self.reason = "fault", "arm_stop_unconfirmed"
            self.trace.freeze("arm_stop_unconfirmed")
            return
        # Resume only after a recoverable operator hold and confirmed handback.
        # Context errors and deadline faults still end the recording.
        if self.capture is not None:
            if pause_capture:
                self.capture.pause()
            elif self.capture.frames or state == "fault" or self.lease is not None:
                self.capture.finish(reason)
        self.lease = self.target = None
        self.next_due_ns = None
        self.state, self.reason = state, reason

    def update_context(self, context):
        with self.lock:
            if self.closed:
                raise ValueError("executor_closed")
            try:
                measured = self._check_context(context, self.clock())
                if self.lease is not None and self._key(context) != self._key(self.context):
                    raise ValueError("execution_generation_changed")
                if self.context and self._key(context) == self._key(self.context):
                    if (context.token.sequence < self.context.token.sequence
                            or context.token.received_ns < self.context.token.received_ns
                            or context.feedback_ns < self.context.feedback_ns):
                        raise ValueError("execution_context_regressed")
            except ValueError as exc:
                self._halt(str(exc))
                raise
            self.context = replace(context, joints=measured)

    def offer(self, target):
        with self.lock:
            if self.lease is None or self.closed:
                raise ValueError("executor_not_armed")
            if self.holding_reference:
                raise ValueError("explicit_rearm_required_after_hold")
            try:
                now = self.clock()
                self._check_context(self.context, now)
                if not isinstance(target, OfflineTarget) or not isinstance(target.token, IntentToken):
                    raise ValueError("offline_target_required")
                if target.model_sha256 != MODEL_SHA256:
                    raise ValueError("target_model_mismatch")
                context = self.context
                if (target.token.session_epoch != context.token.session_epoch
                        or target.token.generation != context.token.generation
                        or target.token.mapping_epoch != context.token.mapping_epoch
                        or target.token.identity != context.token.identity
                        or target.feedback_epoch != context.feedback_epoch):
                    raise ValueError("target_generation_mismatch")
                if (not self._integer(target.deadline_ns) or not self._integer(target.token.received_ns)
                        or not self._integer(target.token.sequence)
                        or not target.token.received_ns <= now < target.deadline_ns
                        or target.deadline_ns > target.token.received_ns+self.INPUT_AGE_NS
                        or target.token.sequence > context.token.sequence
                        or target.token.received_ns > context.token.received_ns):
                    raise ValueError("target_deadline_or_source_invalid")
                values = self._joints(target.joints)
                if self.target and target.token.sequence <= self.target.token.sequence:
                    return False
                if not self.has_emitted and self.target is None:
                    if now-self.armed_ns >= self.FIRST_TARGET_WAIT_NS:
                        raise ValueError("executor_first_target_timeout")
                    # No reference has been sent. The first interpolation starts
                    # now, without credit for time spent waiting on numerical IK.
                    self.last_emit_ns = now
                    self.next_due_ns = now+self.PERIOD_NS
                self.target = OfflineTarget(target.token, values, target.deadline_ns,
                                            target.feedback_epoch, target.model_sha256)
                self.last_target_install = {"sequence": target.token.sequence, "at_ns": now,
                    "remaining_ms": (target.deadline_ns-now)/1e6,
                    "source_age_ms": (now-target.token.received_ns)/1e6}
                self.trace.event("target_installed", sequence=target.token.sequence,
                    remaining_ms=(target.deadline_ns-now)/1e6,
                    source_age_ms=(now-target.token.received_ns)/1e6)
                self.trace.observe("source_to_install", now-target.token.received_ns)
                return True
            except ValueError as exc:
                self._halt(str(exc))
                raise

    def tick(self):
        with self.lock:
            if self._thread and self._thread.is_alive() and threading.current_thread() is not self._thread:
                raise ValueError("scheduler_owns_tick")
            if self.closed or self.lease is None or self.state == "fault":
                return None
            now = self.clock()
            try:
                self._check_context(self.context, now)
                if now < self.last_emit_ns:
                    raise ValueError("executor_clock_regressed")
                gap = now-self.last_emit_ns
                if self.has_emitted:
                    self.max_gap_ns = max(self.max_gap_ns, gap)
                if self.has_emitted and gap > self.MAX_GAP_NS:
                    if self.gap_policy == "halt":
                        raise ValueError("executor_schedule_gap")
                if not self.has_emitted and self.target is None and now-self.armed_ns >= self.FIRST_TARGET_WAIT_NS:
                    raise ValueError("executor_first_target_timeout")
                if self.target is not None and now >= self.target.deadline_ns:
                    raise ValueError("executor_target_expired")
                if now < self.next_due_ns:
                    return None
                # Waiting for IK never sends a fabricated initial motion frame.
                if self.target is None:
                    self.next_due_ns += ((now-self.next_due_ns)//self.PERIOD_NS+1)*self.PERIOD_NS
                    return None
                dt = min(gap/1e9, .02)
                alpha = -math.expm1(-dt/self.smoothing_sec)
                bound = self.velocity*dt
                values = tuple(p+max(-bound, min(bound, (q-p)*alpha))
                               for p, q in zip(self.reference, self.target.joints))
                self._joints(values)
                frame = ReferenceFrame(JOINT_NAMES, values, (0.,)*14, (0.,)*14,
                                       self.target.token.sequence, now, self.target.deadline_ns,
                                       offline=self.bus.offline)
                self.bus.record(self.lease, frame)
                if self.capture is not None:
                    self.capture.append(now, values)
            except Exception as exc:
                self._halt(str(exc), "fault")
                return None
            # Advance only after successful recording, never on a rejected write.
            was_emitted = self.has_emitted
            self.reference, self.last_emit_ns = values, now
            self.has_emitted = True
            # Keep an absolute 10 ms phase. Scheduling the next frame at
            # now+period would accumulate every OS wake-up delay and lower Hz.
            # Skip elapsed slots, but never emit a burst to repay them.
            self.max_lateness_ns = max(self.max_lateness_ns, now-self.next_due_ns)
            self.next_due_ns += ((now-self.next_due_ns)//self.PERIOD_NS+1)*self.PERIOD_NS
            self.max_gap_ns = max(self.max_gap_ns, gap)
            if was_emitted:
                self.trace.observe("reference_frame_gap", gap)
                for key, limit in (("over_30ms", 30_000_000), ("over_50ms", 50_000_000),
                                   ("over_100ms", 100_000_000)):
                    if gap > limit:
                        self.gap_counts[key] += 1
                if gap > self.MAX_GAP_NS:
                    self.trace.event("reference_late", gap_ms=gap/1e6,
                                     sequence=self.target.token.sequence)
            self.missed_periods += max(0, gap//self.PERIOD_NS-1)
            self.sent_count += 1
            self.state, self.reason = (("holding_reference", "bounded_hold") if self.holding_reference
                                       else ("simulating", None))
            return frame

    def hold_reference(self):
        """Pin the last successful reference, without extending its lease.

        This is a short bounded hold primitive, not a crash-safe physical hold
        or a policy for final handback. The integration owner must supply the
        robot-specific termination strategy. Not wired into preview Grip yet.
        """
        with self.lock:
            if (self.lease is None or self.target is None or not self.has_emitted
                    or self.state == "fault" or self.closed):
                raise ValueError("successful_reference_required_for_hold")
            self._check_context(self.context, self.clock())
            if self.clock() >= self.target.deadline_ns:
                self._halt("executor_target_expired", "fault")
                raise ValueError("executor_target_expired")
            previous = self.target
            self.target = OfflineTarget(previous.token, tuple(self.reference), previous.deadline_ns,
                                        previous.feedback_epoch, previous.model_sha256)
            self.holding_reference = True
            self.state, self.reason = "holding_reference", "bounded_hold"
            self.trace.event("reference_pinned", sequence=previous.token.sequence,
                             deadline_ns=previous.deadline_ns)

    def pause(self, reason="operator_pause"):
        with self.lock:
            self._halt(reason, pause_capture=reason == "operator_not_engaged")

    def stop(self):
        with self.lock:
            self._halt("stopped", "idle")

    def start_scheduler(self):
        with self.lock:
            if self.closed:
                raise ValueError("executor_closed")
            if self._thread and self._thread.is_alive():
                return
            self._quit.clear()
            self._thread = threading.Thread(target=self._run, name="a3-offline-reference", daemon=True)
            self._thread.start()

    def _run(self):
        while not self._quit.is_set():
            self.tick()
            with self.lock:
                delay = max(0., (self.next_due_ns-self.clock())/1e9) if self.next_due_ns else .01
            self._quit.wait(min(.01, delay))

    def close(self):
        with self.lock:
            self.stop()
            self.closed = True
            self._quit.set()
            thread = self._thread
        if thread and thread is not threading.current_thread():
            thread.join(1.)
            if thread.is_alive():
                raise RuntimeError("offline_scheduler_stop_unconfirmed")

    def status(self):
        with self.lock:
            return {"state": self.state, "reason": self.reason, "offline": self.bus.offline,
                    "output_active": bool(not self.bus.offline and self.bus.transmitted), "physical_confirmed": False,
                    "authority_released": None, "sent_count": self.sent_count,
                    "missed_periods": self.missed_periods, "max_gap_ns": self.max_gap_ns,
                    "max_lateness_ns": self.max_lateness_ns,
                    "gap_policy": self.gap_policy, "gap_counts": dict(self.gap_counts),
                    "waiting_first_target": self.lease is not None and not self.has_emitted,
                    "has_emitted": self.has_emitted,
                    "first_fault": self.first_fault,
                    "last_target_install": self.last_target_install,
                    "holding_reference": self.holding_reference,
                    "local_lease_held": self.lease is not None}


# Both adapters share this exact implementation; retain old name for tests and
# preview imports rather than creating a second hardware state machine.
ReferenceExecutor = OfflineExecutor
