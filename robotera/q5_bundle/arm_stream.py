"""Q5 dual-arm execution owner; no IK and no vendor MPC in this loop.

Same gate/lease/envelope contract as ``unitree/g1/arm_stream.py``, because
``teleop_control`` and ``motion_control`` are shared shape. The differences are
deliberate and are the whole point of this file:

* transport is ``/wr1_controller/commands`` (HybridJointCommand, position only),
  not ``rt/arm_sdk``; there is no takeover weight and no action 99,
* feedback comes from the shared ``/joint_states`` snapshot,
* "handback" means: stop advancing, hold the measured pose, and wait for fresh
  stationary feedback. It never claims a vendor reset happened.

Position mode has no weight ramp, so the reference itself is the safety ramp:
the first live target starts from the measured joints and every tick applies a
120 ms exponential filter plus a 1 rad/s slew limit, exactly like the G1 servo
path. A single large target can therefore never become one large motor step.
"""

from __future__ import annotations

import copy
import hashlib
import hmac
import json
import math
import secrets
import threading
import time
import xml.etree.ElementTree as ET
from collections import OrderedDict
from pathlib import Path

from common.motion.envelope import IDENTITY, MotionEnvelope
from common.motion.protocol import envelope, validate, vector
from motion.ik import ARM_JOINT_NAMES, DOF

LOCKED_JOINT_NAMES = (
    "ankle_joint",
    "knee_joint",
    "hip_joint",
    "waist_yaw_joint",
    "neck_yaw_joint",
    "neck_pitch_joint",
)
SCHEMA = "motus.q5-calibration.v1"
PROFILE_ID = "robotera_q5_dual_arm_relative_v1"
ACTIVE_FSM_STATE = 4
MAX_FEEDBACK_AGE_NS = 200_000_000
MAX_FSM_AGE_NS = 500_000_000
TARGET_MAX_NS = 300_000_000
SMOOTH_TAU_S = 0.12
SLEW_RAD_S = 1.0
RELEASE_TIMEOUT_NS = 10_000_000_000
TICK_S = 0.01
HOLD_RATE_S = 0.05


class ArmStreamExecutor:
    """Q5 position executor and the gate consumed by teleop/motion control."""

    def __init__(self, cfg, namespace, *, channel=None, sample=None, fsm=None,
                 clock=time.monotonic_ns):
        if not namespace:
            raise ValueError("invalid_robot_namespace")
        self.cfg, self.ns = cfg, namespace
        self.gate = self
        self.clock = clock
        self.lock = threading.RLock()
        self._management_lock = threading.RLock()
        self._management_receipt = None
        self._channel = channel
        self._sample = sample
        self._fsm = fsm
        self._closed = threading.Event()
        self._thread = None
        self._publisher = self.accept_control
        self.boot_id = secrets.token_hex(16)
        self.session_id = self.secret = None
        self.seq = self.applied_seq = -1
        self._epoch = -1
        self.state, self.reason = "idle", None
        self.profile = self.profile_sha256 = None
        self.profile_error = "calibration_missing"
        self.limits, self.torque_limits, self.velocity = [], [], 1.0
        self.latest = self.last_q = None
        self.last_emit = self.clock()
        self.record_sink = None
        self.replay_deadline_ns = None
        self._proofs = OrderedDict()
        self._proof = None
        self._prepared = False
        self._generation = 0
        self._hold_ns = self._hold_confirmed_ns = None
        self._hold_q = None
        self._hold_confirmed = False
        self._recoverable = False
        self.release_requested = False
        self._operation = None
        self._operations = OrderedDict()
        self._settle = None
        self._last_hold_publish = 0
        self._last_feedback = {"q": [], "dq": [], "arm_ns": 0, "fault": True}
        self.first_fault = None
        self.motion_control = None
        self._channel_owner = "teleop_control"
        self._acquired = False
        self._tick_s = 1.0 / min(500.0, max(10.0, float(cfg.get("publish_rate_hz", 100.0))))
        self._hold_period_ns = int(1e9 / min(50.0, max(2.0, float(cfg.get("hold_rate_hz", 20.0)))))
        self._slew = float(cfg.get("max_reference_speed_rad_s", SLEW_RAD_S))
        self._tau = float(cfg.get("smoothing_tau_s", SMOOTH_TAU_S))
        self._release_timeout_ns = int(float(cfg.get("release_timeout_s", 10.0)) * 1e9)

    # 鈹€鈹€ profile / feedback 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    def configure_profile(self, path, velocity=1.0, *, expected_sha256=None):
        with self.lock:
            if self.session_id or (self._operation and self._operation["state"] != "completed"):
                raise ValueError("calibration_requires_idle")
        raw = Path(path).read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        if expected_sha256 is not None and digest != expected_sha256:
            raise ValueError("executor_calibration_mismatch")
        p = json.loads(raw)
        if p.get("schema") != SCHEMA or p.get("profile_id") != PROFILE_ID:
            raise ValueError("q5_calibration_schema")
        if p.get("arm_joint_names") != list(ARM_JOINT_NAMES):
            raise ValueError("q5_joint_order")
        model_path = Path(p["urdf_path"])
        if not model_path.is_absolute():
            model_path = Path(path).parent / model_path
        data = model_path.read_bytes()
        if hashlib.sha256(data).hexdigest() != p["urdf_sha256"]:
            raise ValueError("calibration_model_changed")
        joints = {j.attrib["name"]: j for j in ET.fromstring(data).findall("joint")}
        limits = [(float(joints[n].find("limit").attrib["lower"]),
                   float(joints[n].find("limit").attrib["upper"]))
                  for n in ARM_JOINT_NAMES]
        vmax = min(float(joints[n].find("limit").attrib["velocity"]) for n in ARM_JOINT_NAMES)
        if type(velocity) not in (int, float) or not math.isfinite(velocity) or not 0 < velocity <= vmax:
            raise ValueError("joint_velocity_limit")
        with self.lock:
            self.profile, self.profile_sha256 = p, digest
            self.limits = limits
            self.torque_limits = []
            self.velocity = float(velocity)
            self.profile_error = None

    @property
    def versions(self):
        if self.profile is None:
            raise ValueError("calibration_missing")
        return {"model_version": self.profile["urdf_sha256"],
                "calibration_version": self.profile_sha256,
                "frame": self.profile["torso_frame"]}

    @property
    def opening(self):
        return False

    def cancel_preparation(self):
        with self.lock:
            self._generation += 1
            self._prepared = False

    def _sample_locked(self):
        """Return one validated joint sample; never refreshes its own age."""
        if self._sample is None:
            raise ValueError("feedback_unavailable")
        snap = self._sample()
        joints = snap.get("joints") or {}
        missing = [n for n in ARM_JOINT_NAMES if n not in joints]
        if missing:
            raise ValueError("arm_feedback_missing")
        missing = [n for n in LOCKED_JOINT_NAMES if n not in joints]
        if missing:
            raise ValueError("body_feedback_missing")
        values = snap.get("velocities") or {}
        q = vector([joints[n] for n in ARM_JOINT_NAMES], DOF, "feedback_q")
        dq = vector([float(values.get(n, 0.0)) for n in ARM_JOINT_NAMES], DOF, "feedback_dq")
        arm_ns = snap.get("received_monotonic_ns")
        if type(arm_ns) is not int:
            raise ValueError("feedback_timestamp_missing")
        if not 0 <= self.clock() - arm_ns <= MAX_FEEDBACK_AGE_NS:
            raise ValueError("arm_feedback_stale")
        locked = {n: float(joints[n]) for n in LOCKED_JOINT_NAMES}
        return {"q": q, "dq": dq, "arm_ns": arm_ns, "locked_joints": locked,
                "fault": bool(snap.get("stale"))}

    def _snapshot(self):
        try:
            sample = self._sample_locked()
        except (ValueError, TypeError, KeyError):
            return copy.deepcopy(self._last_feedback)
        self._last_feedback = {**sample}
        return copy.deepcopy(sample)

    def _fresh(self):
        s = self._sample_locked()
        self._last_feedback = {**s}
        return s, s["q"], s["dq"]

    def _fsm_status(self):
        if self._fsm is None:
            raise ValueError("q5_fsm_unavailable")
        value = self._fsm() or {}
        if value.get("available") is not True or value.get("fresh") is not True:
            raise ValueError("q5_fsm_not_fresh")
        return value

    def _fsm_active(self):
        value = self._fsm_status()
        if value.get("state") != ACTIVE_FSM_STATE:
            raise ValueError("q5_fsm_not_active")
        return value

    def feedback_epoch(self):
        return 0

    # 鈹€鈹€ lifecycle 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    def start(self):
        with self.lock:
            if self._thread and self._thread.is_alive():
                return
            if self.session_id:
                raise ValueError("executor_restart_requires_confirmed_release")
            if self._channel is None:
                raise ValueError("command_channel_unavailable")
            self._closed.clear()
            self._thread = threading.Thread(target=self._run, name="q5-arm-stream", daemon=True)
            self._thread.start()

    def stop(self):
        with self.lock:
            if self.session_id or (self._operation and self._operation["state"] not in ("completed", "failed")):
                result = self.dispatch("stop", {})
                if result.get("error") or not result.get("authority_released"):
                    return result
            self._closed.set()
        worker = self._thread
        if worker and worker is not threading.current_thread():
            worker.join(0.5)
        self._release_channel()
        return {"state": "idle", "authority_released": True}

    def _run(self):
        while not self._closed.is_set():
            begin = time.monotonic()
            try:
                self.tick()
            except Exception as exc:  # keep the loop; tick already recorded fault
                with self.lock:
                    self.state, self.reason = "fault", str(exc)[:160] or type(exc).__name__
            self._closed.wait(max(0.0, self._tick_s - (time.monotonic() - begin)))

    # 鈹€鈹€ lease 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    def _authorized(self, args):
        return (bool(self.session_id) and args.get("session_id") == self.session_id
                and isinstance(args.get("secret"), str)
                and hmac.compare_digest(args["secret"], self.secret))

    def _acquire_channel(self):
        if self._channel is None:
            raise ValueError("command_channel_unavailable")
        if self._acquired:
            return
        acquire = getattr(self._channel, "acquire", None)
        if acquire is not None and acquire(self._channel_owner) is not True:
            raise ValueError("command_in_progress")
        self._acquired = True

    def _release_channel(self):
        if self._channel is not None and self._acquired:
            release = getattr(self._channel, "release", None)
            if release is not None:
                release(self._channel_owner)
        self._acquired = False

    def _publish(self, positions):
        if self._channel is None:
            raise ValueError("command_channel_unavailable")
        written = self._channel.publish(positions)
        if written is not True:
            raise ValueError("command_write_failed")

    def set_joint_publisher(self, callback):
        self._publisher = callback

    def publish_joint_command(self, packet):
        if self._publisher is None:
            raise ValueError("local_command_unavailable")
        return self._publisher(packet)

    def install_motion_envelope(self, record):
        proof = MotionEnvelope.from_record(record, dof=DOF)
        with self.lock:
            if record["session_id"] != self.session_id or record["boot_id"] != self.boot_id:
                raise ValueError("motion_envelope_session")
            if not proof.matches(record, now_ns=self.clock()):
                raise ValueError("motion_envelope_expired")
            self._proofs[record["seq"]] = proof
            while len(self._proofs) > 8:
                self._proofs.popitem(last=False)

    def accept_control(self, packet, *, replay=False):
        with self.lock:
            if (not self.session_id or self.state not in ("ready", "active", "hold")
                    or self.release_requested):
                raise ValueError("motion_not_armed")
            lease = {"boot_id": self.boot_id, "session_id": self.session_id,
                     "secret": self.secret}
            body = validate(packet, lease, mode="joint_position", dof=DOF, now=self.clock(),
                            previous_seq=self.seq, previous_epoch=self._epoch,
                            **self.versions)
            if self.state == "hold":
                if not self._recoverable:
                    raise ValueError("hold_not_resumable")
                ready_after = self._continuation_after()
                if ready_after is None or body["generated_ns"] < ready_after:
                    return False
            if any(not lo <= q <= hi for q, (lo, hi) in zip(body["values"], self.limits)):
                self.hold("joint_limit")
                raise ValueError("joint_limit")
            proof = self._proofs.get(body["seq"])
            if not replay and (proof is None or not proof.matches(body, now_ns=self.clock())):
                self.hold("motion_envelope_unavailable", recoverable=True)
                raise ValueError("motion_envelope_unavailable")
            self._fresh()
            self.latest, self._proof = body, proof
            self.seq, self._epoch = body["seq"], body["mapping_epoch"]
            self.state, self.reason = "ready", None
            self._recoverable = self._hold_confirmed = False
            self._hold_ns = self._hold_q = None
            return True

    def hold(self, reason="operator_pause", release=False, *, recoverable=False):
        with self.lock:
            if self.session_id or self._acquired:
                if self.state not in ("hold", "fault"):
                    # Seed the hold reference now, so a pause is resumable even
                    # before the loop's next 10 ms tick. Stationary evidence is
                    # still collected by tick(); this is only the reference.
                    self._hold_ns = self.clock()
                    self._hold_q = list(self.last_q) if self.last_q else None
                    self._hold_confirmed = False
                if self.state != "fault":
                    self.state, self.reason = "hold", reason
            self._generation += 1
            if self.record_sink is not None:
                self.record_sink.pause()
            self.latest = self._proof = None
            self.release_requested |= release
            self._recoverable = bool(recoverable and not self.release_requested
                                     and self.state != "fault")
            return self.status()

    def _continuation_after(self):
        if self.state != "hold" or not self._recoverable or self.release_requested:
            return None
        return self._hold_ns

    def confirm_operator_reset(self):
        with self.lock:
            op = self._operation
            if not op or op["state"] == "completed":
                if not self.session_id and not self._acquired:
                    return False
                self._release({"retry": True}, operator_reset=True)
                op = self._operation
            op["operator_reset"] = True
            if op.get("handback_confirmed") or op["state"] in ("failed", "unknown"):
                self._complete_release(op, physical_confirmed=False)
            return True

    # 鈹€鈹€ dispatch 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    def dispatch(self, action, args):
        if action in ("stop", "end_operator_session"):
            self.cancel_preparation()
        with self._management_lock:
            try:
                ident = args.get("request_id")
                receipt = self._management_receipt
                if ident is not None and action in ("claim", "resume"):
                    if not isinstance(ident, str) or not ident:
                        raise ValueError("invalid_management_request")
                    if receipt and ident == receipt["id"]:
                        if action != receipt["action"]:
                            raise ValueError("invalid_management_request")
                        return dict(receipt["result"])
                result = self._dispatch(action, args)
                if not result.get("error") and ident is not None and action in ("claim", "resume"):
                    self._management_receipt = {"id": ident, "action": action,
                                                "result": dict(result)}
                return result
            except (ValueError, RuntimeError, OSError) as exc:
                return {"state": "error", "code": str(exc), "error": str(exc)}

    def _dispatch(self, action, args):
        try:
            if action == "info":
                return self.info()
            if action == "start":
                self.start()
                return {"state": "ready"}
            if action == "prepare_operator_session":
                if self.cfg.get("live_enabled") is not True:
                    raise ValueError("live_disabled")
                self._fresh()
                self._fsm_active()
                self._prepared = True
                return {"state": "ready", "prepared": True}
            if action == "claim":
                return self._claim()
            if action == "resume":
                if not self._authorized(args):
                    raise ValueError("invalid_lease")
                with self.lock:
                    if (self.state != "hold" or self.release_requested
                            or self._hold_ns is None):
                        raise ValueError("hold_not_resumable")
                    self._fresh()
                    self.state, self.reason = "ready", None
                    self.session_id, self.secret = secrets.token_hex(16), secrets.token_hex(32)
                    self.seq = self.applied_seq = self._epoch = -1
                    self._proofs.clear()
                    self.latest = self._proof = None
                    self._hold_confirmed = False
                    self.last_emit = self.clock()
                    return {"state": "ready", "boot_id": self.boot_id,
                            "session_id": self.session_id, "secret": self.secret}
            if action in ("pause", "recoverable_hold"):
                if not self._authorized(args):
                    raise ValueError("invalid_lease")
                return self.hold("ik_recoverable" if action == "recoverable_hold"
                                 else "operator_pause",
                                 recoverable=action == "recoverable_hold")
            if action == "operator_reset":
                return self._release({"retry": True}, operator_reset=True)
            if action == "finish_status":
                ident = args.get("operation_id")
                with self.lock:
                    op = self._operations.get(ident) if ident else self._operation
                    if op is None:
                        raise ValueError("unknown_finish_operation")
                    return copy.deepcopy(op)
            if action in ("release", "finish", "stop", "end_operator_session"):
                ident = args.get("operation_id") or args.get("request_id")
                if action not in ("stop", "end_operator_session") and isinstance(ident, str) and ident in self._operations:
                    return copy.deepcopy(self._operations[ident])
                if args.get("session_id") or args.get("secret"):
                    if not self._authorized(args):
                        raise ValueError("invalid_lease")
                return self._release(args, cancel_pending=action in ("stop", "end_operator_session"))
            raise ValueError("unknown_action")
        except (ValueError, RuntimeError, OSError) as exc:
            return {"state": "error", "code": str(exc), "error": str(exc)}

    def _claim(self):
        with self.lock:
            if self.session_id or self._acquired:
                raise ValueError("motion_owned")
            if self._operation and self._operation["state"] not in ("completed", "failed"):
                raise ValueError("release_pending")
            if not self._prepared or self.cfg.get("live_enabled") is not True:
                raise ValueError("live_not_prepared")
            if self.profile is None:
                raise ValueError("calibration_missing")
            generation = self._generation
            s, q, dq = self._fresh()
            self._fsm_active()
        self._acquire_channel()
        try:
            with self.lock:
                if generation != self._generation:
                    raise ValueError("claim_cancelled")
                s, q, dq = self._fresh()
                self._fsm_active()
                self.session_id, self.secret = secrets.token_hex(16), secrets.token_hex(32)
                self.seq = self.applied_seq = self._epoch = -1
                self._proofs.clear()
                self.latest = self._proof = None
                self.state, self.reason = "ready", None
                self.last_q, self.last_emit = list(q), self.clock()
                self._hold_confirmed = False
                self.release_requested = False
                self._operation = None
                self.replay_deadline_ns = None
                return {"state": "ready", "boot_id": self.boot_id,
                        "session_id": self.session_id, "secret": self.secret}
        except Exception:
            if not self.session_id:
                self._release_channel()
            raise

    def _release(self, args, *, cancel_pending=False, operator_reset=False):
        ident = args.get("operation_id") or args.get("request_id")
        if ident is not None and (not isinstance(ident, str) or not 1 <= len(ident) <= 128):
            raise ValueError("invalid_operation_id")
        with self.lock:
            if (cancel_pending and not self.session_id and not self._acquired
                    and (self._operation is None or self._operation["state"] == "completed")):
                # Nothing was ever acquired: do not manufacture ownership.
                return {"state": "completed", "authority_released": True,
                        "return_required": False, "return_completed": False,
                        "physical_confirmed": False, "no_op": True}
            if cancel_pending and self._operation and self._operation["state"] not in ("completed", "failed", "unknown"):
                self._operation["cancel_requested"] = True
                return copy.deepcopy(self._operation)
            if ident in self._operations:
                return copy.deepcopy(self._operations[ident])
            if self._operation and self._operation["state"] not in ("completed", "failed", "unknown"):
                return copy.deepcopy(self._operation)
            _, q, _ = self._fresh()
            self.hold("release_requested", release=True)
            # Handback owns the actuator now; a finished replay must not
            # overwrite its state with an expired watchdog.
            self.replay_deadline_ns = None
            self._prepared = False
            ident = ident or secrets.token_hex(16)
            self._operation = {
                "operation_id": ident, "state": "holding", "started_ns": self.clock(),
                "action_id": None, "operator_reset": operator_reset,
                "request_sent": False, "zero_writes": 0,
                "handback_confirmed": False, "physical_confirmed": False,
                "return_completed": False, "authority_released": False}
            self._operations[ident] = self._operation
            while len(self._operations) > 32:
                self._operations.popitem(last=False)
            self._settle = None
            self._last_hold_publish = 0
            return copy.deepcopy(self._operation)

    # 鈹€鈹€ tick / handback 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    @staticmethod
    def _stationary(s, q, dq, after, settle):
        if s["arm_ns"] <= after or max(map(abs, dq)) > .02:
            return False, None
        if settle is None or max(abs(a - b) for a, b in zip(q, settle[1])) > .002:
            return False, (s["arm_ns"], list(q))
        return s["arm_ns"] - settle[0] >= 100_000_000, settle

    def _complete_release(self, op, *, physical_confirmed):
        op.update(state="completed", physical_confirmed=physical_confirmed,
                  return_completed=physical_confirmed, authority_released=True,
                  completed_ns=self.clock())
        self.session_id = self.secret = None
        self._prepared = False
        self.latest = self._proof = None
        self._proofs.clear()
        self.state, self.reason = "idle", ("release_confirmed" if physical_confirmed
                                           else "reset_requested")
        self._hold_confirmed = physical_confirmed
        self.release_requested = False
        self._release_channel()

    def _release_tick(self, s, q, dq):
        op = self._operation
        if op is None or op["state"] in ("completed", "failed", "unknown"):
            return
        now = self.clock()
        if now - op["started_ns"] > self._release_timeout_ns:
            op.update(timed_out_state=op["state"], state="unknown",
                      reason="release_timeout")
            self._settle = None
            return
        if op["state"] == "holding":
            if now - self._last_hold_publish >= self._hold_period_ns:
                self._hold_position(q)
                op["zero_writes"] += 1
            if op.get("operator_reset"):
                op["handback_confirmed"] = True
                self._complete_release(op, physical_confirmed=False)
                return
            if op["zero_writes"] >= 3:
                op["state"] = "confirming_handback"
                op["confirm_started_ns"] = now
                self._settle = None
            return
        if op["state"] == "confirming_handback":
            if now - self._last_hold_publish >= self._hold_period_ns:
                self._hold_position(q)
            stationary, self._settle = self._stationary(
                s, q, dq, op.get("confirm_started_ns", op["started_ns"]), self._settle)
            if stationary:
                op["handback_confirmed"] = True
                self._complete_release(op, physical_confirmed=True)

    def _hold_position(self, q):
        self._publish(dict(zip(ARM_JOINT_NAMES, q)))
        self._last_hold_publish = self.clock()

    def tick(self):
        with self.lock:
            if not self.session_id and not (self._operation
                                            and self._operation["state"] not in ("completed", "failed", "unknown")):
                return
            try:
                s, q, dq = self._fresh()
                op = self._operation
                if op and op["state"] not in ("completed", "failed", "unknown"):
                    self._release_tick(s, q, dq)
                    return
                if self.state == "fault":
                    return
                now = self.clock()
                if self.replay_deadline_ns is not None and now >= self.replay_deadline_ns:
                    self.hold("replay_watchdog")
                    self.replay_deadline_ns = None
                if self.latest and now >= self.latest["valid_until_ns"]:
                    self.hold("command_timeout", recoverable=True)
                if self.state == "hold":
                    if self._hold_ns is None:
                        self._hold_q, self._hold_ns = list(q), now
                    if self._hold_q is None:
                        self._hold_q = list(q)
                    if (not self._hold_confirmed and s["arm_ns"] > self._hold_ns
                            and max(map(abs, dq)) <= .02
                            and max(abs(a - b) for a, b in zip(q, self._hold_q)) <= .02):
                        self._hold_confirmed = True
                        self._hold_confirmed_ns = now
                    if now - self._last_hold_publish >= self._hold_period_ns:
                        self._hold_position(q)
                    return
                self._fsm_active()
                if self.latest is None:
                    return
                dt = max(0., min((now - self.last_emit) / 1e9, .05))
                smooth_dt = max(0., min((now - self.last_emit) / 1e9, .05))
                if self.replay_deadline_ns is not None:
                    # Replay sends recorded references unchanged; only the
                    # watchdog and the lease still apply.
                    next_q = list(self.latest["values"])
                else:
                    alpha = -math.expm1(-smooth_dt / self._tau)
                    max_step = min(self._slew, self.velocity) * smooth_dt
                    next_q = [p + max(-max_step, min(max_step, alpha * (t - p)))
                              for p, t in zip(self.last_q, self.latest["values"])]
                if any(not lo <= x <= hi for x, (lo, hi) in zip(next_q, self.limits)):
                    self.hold("joint_limit")
                    return
                if self.replay_deadline_ns is None and (
                        not self._proof
                        or not self._proof.allows(self.latest, q, self.last_q, next_q,
                                                  now_ns=now)):
                    self.hold("motion_envelope_exceeded", recoverable=True)
                    return
                if self.clock() >= self.latest["valid_until_ns"]:
                    self.hold("command_timeout", recoverable=True)
                    return
                self._publish(dict(zip(ARM_JOINT_NAMES, next_q)))
                self.last_q, self.last_emit = list(next_q), now
                self._record("target", s, self.latest)
                self.applied_seq = self.latest["seq"]
                self.state, self.reason = "active", None
            except Exception as exc:
                if self.record_sink is not None:
                    self.record_sink.pause()
                if (self._operation and self._operation.get("operator_reset")
                        and self._operation["state"] in ("holding", "confirming_handback")):
                    self._operation.update(state="failed", reason=str(exc))
                    self.state, self.reason = "fault", str(exc)
                    self.latest = self._proof = None
                    return
                if str(exc) in ("arm_feedback_stale", "body_feedback_missing",
                                "q5_fsm_not_active", "q5_fsm_not_fresh",
                                "feedback_timestamp_missing") and self.state != "fault":
                    try:
                        self.hold(str(exc), recoverable=self.state in ("ready", "active")
                                  or self._recoverable)
                    except ValueError:
                        pass
                    self._hold_confirmed = False
                    return
                self.latest = self._proof = None
                self.state, self.reason = "fault", str(exc)
                if self.first_fault is None:
                    self.first_fault = {"reason": str(exc), "monotonic_ns": self.clock()}
                if self._operation and self._operation["state"] not in ("completed", "failed", "unknown"):
                    self._operation.update(state="failed", reason=str(exc))

    def _record(self, kind, sample, command):
        sink = self.record_sink
        if sink is None:
            return
        sink.append({"kind": kind, "t_ns": self.clock(), "target_q": list(self.last_q),
                     "feedback_q": list(sample["q"]), "feedback_dq": list(sample["dq"]),
                     "feedback_ns": sample["arm_ns"], "source_sequence": command["source_seq"],
                     "mapping_epoch": command["mapping_epoch"],
                     "sdk_sequence": command["seq"], "session_id": self.session_id})

    def write_replay(self, command):
        """Internal trajectory path: exact references with the same lease gate."""
        with self.lock:
            if self.replay_deadline_ns is None or self.clock() >= self.replay_deadline_ns:
                raise ValueError("replay_watchdog")
            if self.state not in ("ready", "active") or self.release_requested:
                raise ValueError("replay_not_armed")
            self.accept_control(command, replay=True)
            self.tick()
            if self.applied_seq != command["seq"]:
                raise ValueError(self.reason or "replay_not_applied")
            self.latest = self._proof = None

    def awaiting_late_rest(self, operation_id):
        return False

    # 鈹€鈹€ status 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€

    def _continuation_status(self):
        after = self._continuation_after()
        return {"continuation_ready": after is not None, "continuation_after_ns": after}

    def status(self):
        with self.lock:
            release_reason = (self._operation.get("reason") if self._operation
                              and self._operation["state"] in ("unknown", "failed") else None)
            release = copy.deepcopy(self._operation)
            feedback = copy.deepcopy(self._last_feedback)
            result = {
                "state": self.state, "reason": release_reason or self.reason,
                "boot_id": self.boot_id, "session_id": self.session_id,
                "sequence": self.seq, "applied_sequence": self.applied_seq,
                "feedback": feedback, "commanded_q": copy.deepcopy(self.last_q),
                "ownership_held": bool(self.session_id or self._acquired
                                       or (self._operation
                                           and self._operation["state"] != "completed")),
                "output_active": self.state == "active",
                "stop_confirmed": self._hold_confirmed,
                "hold_confirmed": self._hold_confirmed,
                "hold_confirmed_ns": self._hold_confirmed_ns,
                "resume_ready": self.state == "hold" and not self.release_requested
                                and self._hold_ns is not None,
                "release_requested": self.release_requested,
                "weight": 1.0,
                "monotonic_ns": self.clock(),
                "timing_policy": {"target_max_ms": 300, "feedback_hold_ms": 100,
                                  "feedback_fault_timeout_ms": 300,
                                  "recoverable_hold": True, "management_retry_ms": 300},
                "first_fault": copy.deepcopy(self.first_fault),
                "release": release,
            }
            result.update(self._continuation_status())
            return result

    def info(self):
        fields = self.motion_control.feedback_fields() if self.motion_control else {}
        return {**self.status(), **fields,
                "calibration_sha256": self.profile_sha256,
                "calibration_error": self.profile_error}
