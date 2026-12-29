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
import socket
import threading
import time

from .teleop_kinematics import JOINT_NAMES, POSITION_LIMITS, finite_vector
from .teleop_motion_player import MOTION_PLAYER_PORT, child_mdu_host


DEFAULT_ARM_OUTPUT_LOCK = "/opt/phanthy-motus/data/a3-arm-output.lock"
# The bridge waits 4 s between MDU polls. This deadline starts at probe time.
MOTION_PLAYER_MAX_AGE_NS = 5_000_000_000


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


# Reserve up to 0.5 s for this TCP probe in the 4 s polling cycle. A timeout
# is unknown, never evidence that the player stopped.
def verify_motion_player_stopped(host=None, port=MOTION_PLAYER_PORT, timeout=.5):
    """Actively probe MDU motion_player RPC port; fail closed if listening or unreachable."""
    if host is None:
        host = child_mdu_host()
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        sock.connect((host, int(port)))
    except ConnectionRefusedError:
        return True
    except OSError as exc:
        raise ValueError(f"motion_player_status_unverifiable: {exc}") from exc
    else:
        raise ValueError("motion_player_port_56444_still_listening")
    finally:
        sock.close()


class ArmLease:
    """Cross-process advisory lease. All Motus arm writers must participate.

    A lock does not stop vendor or external publishers. Those must be checked
    independently before enabling hardware output. Never unlink the lock file:
    doing so could create two separately locked inodes.
    """
    def __init__(self, path):
        self.path = Path(path)
        self.fd = None

    def acquire(self):
        if self.fd is not None:
            raise ValueError("arm_lease_already_held")
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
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
        self.max_ages = {"mode": mode_age_ns, "estop": estop_age_ns, "authority": MOTION_PLAYER_MAX_AGE_NS}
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
            motion = None
            if isinstance(response, dict):
                header, info = response.get("header"), response.get("info")
                if (isinstance(header, dict) and str(header.get("code")) == "0"
                        and isinstance(info, dict)):
                    action, status = info.get("current_action"), info.get("status")
                    if isinstance(action, str) and action.startswith("MotionControlAction_"):
                        motion = (action == "MotionControlAction_MOTION"
                                  and status == "MotionControlActionStatus_RUNNING")
            self._update("mode", motion, received_ns)

    def update_estop(self, payload, *, received_ns):
        # Require the three stop switches explicitly. Protobuf adapters must
        # materialize default bool fields via the message API, not assume an
        # omitted field in an arbitrary JSON object means false.
        with self.lock:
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
            self._update("estop", active, received_ns)

    def update_authority(self, *, motion_player_stopped, received_ns):
        """Only a new MDU probe can renew the stopped observation."""
        with self.lock:
            old = self.samples.get("authority")
            stopped = motion_player_stopped is True
            if old and type(received_ns) is int and received_ns <= old[1]:
                if received_ns == old[1] and not stopped:
                    self.samples["authority"] = (False, old[1])
                return self.samples["authority"][0]
            try:
                self._update("authority", stopped, received_ns)
            except ValueError:
                # Keep the last timestamp so a delayed success cannot undo a rejection.
                if old:
                    self.samples["authority"] = (False, old[1])
                return False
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
            return ControlObservation(self.clock_id, min(stamps), values["mode"], values["estop"],
                external_writer_absent, values["authority"] is True, "periodic_mdu_56444_probe+live_arm_monitor")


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
                 begin_output=None):
        if not all(callable(f) for f in (publish, observe, stop_strategy)):
            raise ValueError("real_output_callbacks_required")
        if not clock_id or type(max_observation_age_ns) is not int or not 0 < max_observation_age_ns <= 5_000_000_000:
            raise ValueError("invalid_control_observation_policy")
        self.publish, self.observe, self.stop_strategy = publish, observe, stop_strategy
        self.forward_deadline = forward_deadline
        self.begin_output = begin_output
        self.clock, self.clock_id = clock, clock_id
        self.max_age = max_observation_age_ns
        self.lease = ArmLease(lock_path)
        self.lock = threading.RLock()
        self.owner = None
        self.transmitted = False
        self.last_stop = None
        self.fault = None

    def _check(self):
        state = self.observe()
        if (not isinstance(state, ControlObservation) or state.clock_id != self.clock_id
                or type(state.observed_ns) is not int or not 0 <= self.clock()-state.observed_ns <= self.max_age
                or state.motion is not True or state.estop is not False
                or state.external_writer_absent is not True or state.motion_player_stopped is not True
                or not isinstance(state.evidence_id, str) or not state.evidence_id):
            raise ValueError("real_control_conditions_unverified")

    def claim(self):
        with self.lock:
            if self.owner is not None:
                raise ValueError("arm_output_busy")
            if self.fault is not None:
                raise ValueError("arm_output_recovery_required")
            self._check()
            self.lease.acquire()
            try:
                if self.begin_output:
                    self.begin_output()
            except Exception:
                self.lease.release()
                raise
            self.owner = secrets.token_hex(16)
            self.transmitted = False
            return self.owner

    def record(self, owner, frame):
        with self.lock:
            if self.owner is None or owner != self.owner:
                raise ValueError("arm_output_lease_mismatch")
            self._check()
            if frame.names != JOINT_NAMES or frame.offline is not False:
                raise ValueError("complete_real_joint_frame_required")
            q = finite_vector(frame.positions, 14, "joint_reference")
            if (any(not low <= value <= high for value, (low, high) in zip(q, POSITION_LIMITS))
                    or frame.velocities != (0.,)*14 or frame.efforts != (0.,)*14
                    or type(frame.deadline_ns) is not int or self.clock() >= frame.deadline_ns):
                raise ValueError("invalid_real_joint_frame")
            # A publisher may send before raising; mark possible activity first.
            self.transmitted = True
            try:
                kwargs = {"deadline_ns": frame.deadline_ns} if self.forward_deadline else {}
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


class _NoLease:
    def acquire(self):
        pass

    def release(self):
        pass


class JointRepeatChannel:
    """Replace legacy per-call joint repeat threads with one cancellable owner.

    Used by the arm_control compatibility entry (not PICO IK) and head_control.
    A new command joins the previous repeater before sending; stop returning
    confirms software write completion, not physical stopping. Only arm
    writers take the cross-process arm lease; pass lock_path=None otherwise.
    ``kind`` names the writer in its thread and errors, independent of the lease.
    """
    def __init__(self, lock_path, kind="arm"):
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.thread = None
        self.kind = kind
        self.lease = ArmLease(lock_path) if lock_path is not None else _NoLease()
        # Arm and head writers stay distinguishable in errors and thread dumps.
        self.stop_unconfirmed = f"{kind}_write_thread_stop_unconfirmed"
        self.thread_name = f"a3-{kind}-repeat"
        self.last_error = None

    def _stop(self):
        self.cancel.set()
        if self.thread:
            self.thread.join(1.)
            if self.thread.is_alive():
                raise RuntimeError(self.stop_unconfirmed)
            self.thread = None
        self.lease.release()

    def stop(self):
        with self.lock:
            self._stop()

    def send(self, publish, duration_ms):
        if not callable(publish) or type(duration_ms) is not int or duration_ms < 0:
            raise ValueError(f"invalid_{self.kind}_repeat_request")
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
            self.thread = threading.Thread(target=repeat, name=self.thread_name, daemon=True)
            try:
                self.thread.start()
            except BaseException:
                self.thread = None
                self.lease.release()
                raise
