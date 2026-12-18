"""A3 reference output adapters, sharing the existing reference executor.

No transport discovery, mode switching or automatic motion_player management.
Robot output requires an explicitly supplied observation source AND validated
stop strategy. The preview card does not construct this adapter.
"""
from __future__ import annotations

from dataclasses import dataclass
import fcntl
import os
from pathlib import Path
import secrets
import threading
import time

from .teleop_motion_player import AUTHORITY_AGE_NS
from .teleop_kinematics import JOINT_NAMES, POSITION_LIMITS, finite_vector


DEFAULT_ARM_OUTPUT_LOCK = "/opt/phanthy-motus/data/a3-arm-output.lock"


def arm_output_lock_path(configured=None):
    return configured or os.environ.get("A3_OUTPUT_LOCK_PATH") or DEFAULT_ARM_OUTPUT_LOCK


def wrapper_bytes(data):
    """Normalize ROS byte[] representations, matching A3Nodes._wrapper_bytes."""
    if isinstance(data, (list, tuple)):
        return b"".join(bytes([part]) if type(part) is int else bytes(part) for part in data)
    return bytes(data)


def decode_emergency(msg):
    """Decode AimDK EmergencyStateChannel protobuf wrapper with explicit switch defaults."""
    if getattr(msg, "serialization_type", None) != "pb":
        raise ValueError("protobuf_emergency_wrapper_required")
    from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel
    from google.protobuf.json_format import MessageToDict
    parsed = EmergencyStateChannel()
    parsed.ParseFromString(wrapper_bytes(msg.data))
    payload = MessageToDict(parsed, preserving_proto_field_name=True)
    data = parsed.data
    required = ("wired_emergency_stop", "wireless_emergency_stop", "software_emergency_stop")
    value = payload.setdefault("data", {})
    for key in required:
        if key not in data.DESCRIPTOR.fields_by_name:
            raise ValueError("emergency_schema_missing_switch")
        value[key] = bool(getattr(data, key))
    field = data.DESCRIPTOR.fields_by_name.get("reason")
    if field is None or field.enum_type is None:
        raise ValueError("emergency_schema_missing_reason")
    value["reason"] = field.enum_type.values_by_number[int(data.reason)].name
    return payload


class ArmLease:
    """Cross-process advisory lease. All Motus arm writers must participate.

    A lock does not stop vendor or external publishers. Those must be checked
    independently before enabling hardware output. Never unlink the lock file:
    doing so could create two separately locked inodes.
    """
    def __init__(self, path, *, shared_fd=None):
        self.path = Path(path)
        self.shared_fd = shared_fd
        self.fd = None

    def acquire(self):
        if self.fd is not None:
            raise ValueError("arm_lease_already_held")
        if self.shared_fd is None:
            fd = os.open(self.path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        else:
            # dup and pass_fds preserve the same open file description. A new
            # open(path) here would lose the lock when the coordinator exits.
            if not os.path.samestat(os.fstat(self.shared_fd), self.path.lstat()):
                raise ValueError("arm_output_lock_changed")
            fd = os.dup(self.shared_fd)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            os.close(fd)
            raise ValueError("arm_output_busy")
        self.fd = fd

    def release(self):
        if self.fd is not None:
            fd, self.fd = self.fd, None
            fcntl.flock(fd, fcntl.LOCK_UN)
            os.close(fd)


@dataclass(frozen=True)
class ControlObservation:
    clock_id: str
    observed_ns: int
    motion: bool | None
    estop: bool | None
    external_writer_absent: bool | None
    motion_player_stopped: bool | None
    evidence_id: str
    authority_deadline_ns: int | None = None


def decode_motion(response):
    """Decode the MDU sample identically at admission and publication."""
    if isinstance(response, dict):
        header, info = response.get("header"), response.get("info")
        if (isinstance(header, dict) and str(header.get("code")) == "0"
                and isinstance(info, dict)):
            action = info.get("current_action")
            if isinstance(action, str) and action.startswith("MotionControlAction_"):
                return (action == "MotionControlAction_MOTION"
                        and info.get("status") == "MotionControlActionStatus_RUNNING")
    return None


ESTOP_AGE_NS = 500_000_000


def emergency_state(payload):
    # Require the three stop switches explicitly. Protobuf adapters must
    # materialize default bool fields via the message API, not assume an
    # omitted field in an arbitrary JSON object means false.
    active = None
    data = payload.get("data") if isinstance(payload, dict) else None
    if isinstance(data, dict):
        keys = ("wired_emergency_stop", "wireless_emergency_stop", "software_emergency_stop")
        switches = [data.get(name) for name in keys]
        alarms = [value for name, value in data.items() if name.endswith("_alarm")]
        if any(value is True for value in (*switches, *alarms)) or data.get("active") is True:
            active = True
        elif all(type(value) is bool for value in switches):
            if (all(type(value) is bool and not value for value in alarms)
                    and data.get("reason") == "Reason_UNDEFINED"
                    and data.get("active", False) is False):
                active = False
    return active


class ControlStateCache:
    """Receive real observations with separate immutable source deadlines.

    No RPC polling or fake ready defaults. A ROS state source or low-frequency
    RPC observer supplies mode; its allowed age must be explicitly chosen from
    the robot contract. A newer estop sample never refreshes an old mode query.
    Control-source evidence is supplied by the integration owner, not MCP args.
    """
    def __init__(self, *, clock_id, mode_age_ns, estop_age_ns=200_000_000,
                 clock=time.monotonic_ns):
        if not isinstance(clock_id, str) or not clock_id:
            raise ValueError("clock_id_required")
        for age in (mode_age_ns, estop_age_ns):
            if type(age) is not int or age <= 0:
                raise ValueError("invalid_state_max_age")
        self.clock_id, self.clock = clock_id, clock
        self.max_ages = {"mode": mode_age_ns, "estop": estop_age_ns, "authority": AUTHORITY_AGE_NS}
        self.lock = threading.RLock()
        self.samples = {}
        self.sequence = 0

    def _update(self, source, value, received_ns):
        now = self.clock()
        if type(received_ns) is not int or not 0 <= now-received_ns <= self.max_ages[source]:
            raise ValueError("invalid_control_state_time")
        old = self.samples.get(source)
        if old is not None and received_ns <= old[1]:
            raise ValueError("control_state_timestamp_not_advanced")
        self.samples[source] = (value, received_ns)
        self.sequence += 1

    def update_mode(self, response, *, received_ns):
        with self.lock:
            self._update("mode", decode_motion(response), received_ns)

    def update_estop(self, payload, *, received_ns):
        with self.lock:
            self._update("estop", emergency_state(payload), received_ns)

    def update_authority(self, *, motion_player_stopped, received_ns):
        """Record only real MDU samples. Reads and external traffic cannot renew them."""
        with self.lock:
            now = self.clock()
            if type(received_ns) is not int or not 0 <= now - received_ns < AUTHORITY_AGE_NS:
                self.samples.pop("authority", None)
                return False
            old = self.samples.get("authority")
            if old and received_ns <= old[1]:
                return old[0]
            stopped = motion_player_stopped is True
            self._update("authority", stopped, received_ns)
            return stopped

    def observation(self, *, external_writer_absent):
        with self.lock:
            now = self.clock()
            values, stamps = {}, []
            for source in self.max_ages:
                value, stamp = self.samples.get(source, (None, 0))
                if not 0 <= now-stamp <= self.max_ages[source]:
                    value = None
                values[source] = value
                stamps.append(stamp)
            authority_deadline = self.samples.get("authority", (None, 0))[1] + AUTHORITY_AGE_NS
            stopped = values["authority"] if now < authority_deadline else None
            mode_deadline = self.samples.get("mode", (None, 0))[1] + self.max_ages["mode"]
            if now >= mode_deadline:
                values["mode"] = None
            # Renewals cannot extend a reference already in the bridge queue.
            estop_deadline = self.samples.get("estop", (None, 0))[1] + self.max_ages["estop"]
            deadline = min(authority_deadline, mode_deadline, estop_deadline)
            return ControlObservation(self.clock_id, min(stamps), values["mode"], values["estop"],
                external_writer_absent, stopped, "manager_stop_ack+56444_probe+live_arm_monitor", deadline)


class RosJointReferenceWriter:
    """Thin standard-JointState sender for a caller-owned robot-domain node.

    Construct only after actual control conditions and stop semantics are
    established. It does not own a loop, thread, mode or control lease.
    """
    def __init__(self, node, message_type, *, before_publish=None):
        self.node, self.message_type = node, message_type
        self.before_publish = before_publish
        self.publisher = None
        self.begin()

    def begin(self):
        if self.publisher is None:
            self.publisher = self.node.create_publisher(self.message_type, "/motion/control/arm_joint_command", 1)

    def cut(self):
        """Terminate this ROS command stream. This is not a hardware brake RPC."""
        if self.publisher is not None:
            if self.node.destroy_publisher(self.publisher) is False:
                raise RuntimeError("arm_publisher_cut_failed")
            self.publisher = None

    def __call__(self, names, positions, velocities, efforts):
        if (tuple(names) != JOINT_NAMES or tuple(velocities) != (0.,)*14
                or tuple(efforts) != (0.,)*14):
            raise ValueError("complete_jointstate_required")
        q = finite_vector(positions, 14, "joint_reference")
        if any(not lo <= value <= hi for value, (lo, hi) in zip(q, POSITION_LIMITS)):
            raise ValueError("joint_reference_limit")
        message = self.message_type()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name, message.position = list(JOINT_NAMES), list(q)
        message.velocity, message.effort = [0.]*14, [0.]*14
        if self.publisher is None:
            raise ValueError("arm_output_cut")
        if self.before_publish is not None:
            self.before_publish(message)
        self.publisher.publish(message)

    def close(self):
        self.cut()


class RobotReferenceBus:
    """One complete, validated JointState reference per call, no repeat threads.

    publish() accepts names/positions/velocity/effort tuples. stop_strategy()
    must implement the A3-specific, independently verified termination behaviour.
    Supplying a callback is not evidence that physical stopping is verified.
    """
    offline = False

    def __init__(self, *, publish, observe, stop_strategy, clock_id, lock_path,
                 clock=time.monotonic_ns, max_observation_age_ns=200_000_000, forward_deadline=False,
                 begin_output=None, lock_fd=None):
        if not all(callable(f) for f in (publish, observe, stop_strategy)):
            raise ValueError("real_output_callbacks_required")
        if not clock_id or type(max_observation_age_ns) is not int or not 0 < max_observation_age_ns <= 5_000_000_000:
            raise ValueError("invalid_control_observation_policy")
        self.publish, self.observe, self.stop_strategy = publish, observe, stop_strategy
        self.forward_deadline = forward_deadline
        self.begin_output = begin_output
        self.clock, self.clock_id = clock, clock_id
        self.max_age = max_observation_age_ns
        self.lease = ArmLease(lock_path, shared_fd=lock_fd)
        self.lock = threading.RLock()
        self.owner = None
        self.transmitted = False
        self.last_stop = None
        self.rate_wait_ns = 0
        self.fault = None

    def _check(self):
        state = self.observe()
        if (not isinstance(state, ControlObservation) or state.clock_id != self.clock_id
                or type(state.observed_ns) is not int or not 0 <= self.clock()-state.observed_ns <= self.max_age
                or state.motion is not True or state.estop is not False
                or state.external_writer_absent is not True or state.motion_player_stopped is not True
                or not isinstance(state.evidence_id, str) or not state.evidence_id):
            raise ValueError("real_control_conditions_unverified")
        return state.authority_deadline_ns

    def claim(self, *, replay=False):
        with self.lock:
            if self.owner is not None:
                raise ValueError("arm_output_busy")
            if self.fault is not None:
                raise ValueError("arm_output_recovery_required")
            self._check()
            self.lease.acquire()
            try:
                if self.begin_output and replay and self.forward_deadline:
                    self.begin_output(replay=True)
                elif self.begin_output:
                    self.begin_output()
            except Exception:
                self.lease.release()
                raise
            self.rate_wait_ns = 0
            self.owner = secrets.token_hex(16)
            self.transmitted = False
            return self.owner

    def record(self, owner, frame):
        with self.lock:
            if self.owner is None or owner != self.owner:
                raise ValueError("arm_output_lease_mismatch")
            authority_deadline = self._check()
            if frame.names != JOINT_NAMES or frame.offline is not False:
                raise ValueError("complete_real_joint_frame_required")
            q = finite_vector(frame.positions, 14, "joint_reference")
            if (any(not low <= value <= high for value, (low, high) in zip(q, POSITION_LIMITS))
                    or frame.velocities != (0.,)*14 or frame.efforts != (0.,)*14
                    or type(frame.deadline_ns) is not int or self.clock() >= frame.deadline_ns):
                raise ValueError("invalid_real_joint_frame")
            deadline = frame.deadline_ns
            if authority_deadline is not None:
                deadline = min(deadline, authority_deadline)
                if self.clock() >= deadline:
                    raise ValueError("real_control_conditions_unverified")
            # A publisher may send before raising; mark possible activity first.
            self.transmitted = True
            try:
                kwargs = ({"deadline_ns": deadline, "rate_limit_rad_s": frame.rate_limit_rad_s}
                          if self.forward_deadline else {})
                self.publish(JOINT_NAMES, q, (0.,)*14, (0.,)*14, **kwargs)
            except Exception:
                self.fault = "arm_write_result_unknown"
                raise

    def release(self, owner):
        with self.lock:
            if owner is None or owner != self.owner:
                return
            if self.transmitted:
                try:
                    receipt = self.stop_strategy()
                    self.last_stop = receipt
                    if not isinstance(receipt, dict) or receipt.get("confirmed") is not True:
                        raise RuntimeError("arm_stop_unconfirmed")
                    if receipt.get("write_error"):
                        # The bus can release a verified stop, but cannot reuse a failed writer.
                        self.fault = ("arm_command_expired" if receipt["write_error"] == "arm_command_expired"
                                      else "arm_command_write_failed")
                except Exception as exc:
                    self.fault = str(exc)
                    # Retain lease on uncertain handback; another local writer
                    # must not take over merely because stop was requested.
                    raise RuntimeError("arm_stop_unconfirmed") from exc
            self.owner = None
            self.lease.release()
            self.transmitted = False


class JointRepeatChannel:
    """Replace legacy per-call arm repeat threads with one cancellable owner.

    This is for the existing arm_control compatibility entry, not PICO IK.
    A new command joins the previous repeater before sending; stop returning
    confirms software write completion, not physical stopping.
    """
    def __init__(self, lock_path):
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.thread = None
        self.lease = ArmLease(lock_path)
        self.last_error = None

    def _stop(self):
        self.cancel.set()
        if self.thread:
            self.thread.join(1.)
            if self.thread.is_alive():
                raise RuntimeError("arm_write_thread_stop_unconfirmed")
            self.thread = None
        self.lease.release()

    def stop(self):
        with self.lock:
            self._stop()

    def send(self, publish, duration_ms):
        if not callable(publish) or type(duration_ms) is not int or duration_ms < 0:
            raise ValueError("invalid_arm_repeat_request")
        with self.lock:
            self._stop()
            self.lease.acquire()
            self.cancel = threading.Event()
            self.last_error = None
            try:
                publish()
            except BaseException:
                self.lease.release()
                raise
            if duration_ms == 0:
                self.lease.release()
                return
            cancel = self.cancel
            def repeat():
                # arm_control accepts any non-negative integer duration. Keep
                # the deadline in integer ns and wait at most one 100 Hz tick.
                now = time.monotonic_ns()
                deadline = now + duration_ms * 1_000_000
                next_due = now + 10_000_000
                try:
                    while not cancel.wait(max(0, min(next_due, deadline) - time.monotonic_ns()) / 1e9):
                        if time.monotonic_ns() >= deadline:
                            break
                        publish()
                        next_due = max(next_due + 10_000_000, time.monotonic_ns())
                except Exception as exc:
                    self.last_error = str(exc)
                finally:
                    self.lease.release()
            self.thread = threading.Thread(target=repeat, name="a3-arm-repeat", daemon=True)
            try:
                self.thread.start()
            except BaseException:
                self.thread = None
                self.lease.release()
                raise
