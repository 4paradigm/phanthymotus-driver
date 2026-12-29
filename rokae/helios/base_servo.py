"""Guard ActuCore Navi twist commands before handing a lease to the VMR worker."""

import copy
import fcntl
import json
import math
import os
import re
import socket
import stat
import subprocess
import threading
import time
from contextlib import ExitStack
from functools import partial
from pathlib import Path
from uuid import uuid4

from common.control import ControlSink, Verdict, parse_descriptor
from common.vendor_runtime import action_schema, tool

from .chassis_move import MAX_ANGULAR_DEG_S, MAX_LINEAR_M_S
from .feedback import positive_number
from .relative_move import DRIVER_ROOT, SERVO_STOP_WAIT_S, acp_notify
from .relative_move_worker import (
    ANGULAR_ACCEL,
    AT_REST_M,
    AT_REST_RAD,
    AT_REST_S,
    FRESH_S,
    LINEAR_ACCEL,
    RESTING_ENV,
)

ZERO = (0.,) * 6
HZ = 10
PERIOD_MS = 1000 // HZ
# Navi's default observation ceiling. Only dry runs may rely on this fallback.
OBS_CAP_MS = 500
# Match ActuCore control_stream.negotiate.ttl_ms at 10 Hz. Never extend
# Navi's two-period lease, even on a frame claiming a longer lifetime.
COMMAND_CAP_MS = 2 * PERIOD_MS
# ActuCore Navi _command_message: build_message plus the negotiated echo.
NAVI_FIELDS = {"schema", "source", "seq", "stamp_ms", "obs_stamp_ms", "ttl_ms",
               "priority", "mode", "dof", "values", "control_interface"}
TOPIC = "/actucore/navi/cmd"
ARM_STOP_GRACE_S = 30
MIN_STOP_GRACE_S = 65  # Arm shutdown plus 30 s stop_only drain and 5 s spare.
# Parent supervision only, never a command lease. Allow one slow bind plus
# wake backoff, then two calls (zero, close) and terminal pipe delivery.
ADMIT_WAIT_S = 4
CLEANUP_WAIT_S = 7
RETRY_TIMEOUT_S = 25  # Same worker budget as relative_move's 15 s stop_only + 10 s grace.


def stop_grace(config):
    """Read the declared budget once. The driver cannot inspect Core's stop policy."""
    value = os.environ.get("HELIOS_SERVO_STOP_GRACE_S")
    try:
        seconds = int(value) if value else config.get("servo_stop_grace_s")
    except ValueError:
        seconds = None
    if seconds is None and not value:
        return None
    # Compose applies the declared budget to the entire driver even when Navi is off.
    if type(seconds) is not int or seconds < ARM_STOP_GRACE_S:
        declared = f"{seconds}s" if type(seconds) is int else "invalid"
        print(f"[base_servo] WARNING: shutdown budget {declared} (HELIOS_SERVO_STOP_GRACE_S). "
              f"Check Compose stop_grace_period. Arm shutdown requires at least {ARM_STOP_GRACE_S}s.", flush=True)
    return seconds if type(seconds) is int and seconds > 0 else None


def deployment(config):
    """Require site speed and observation limits before arming."""
    profile = dict(config)
    flag = os.environ.get("HELIOS_SERVO_MOTION_ENABLED")
    if flag:
        profile["servo_motion_enabled"] = flag == "1"
    limits = {"servo_max_linear_m_s": float, "servo_max_angular_rad_s": float, "servo_max_obs_age_ms": int,
              "servo_call_timeout_ms": int}
    for key, parse in limits.items():
        value = os.environ.get("HELIOS_" + key.upper())
        if value:
            profile[key] = parse(value)
    enabled = profile.get("servo_motion_enabled") is True
    configured = all(profile.get(key) is not None for key in limits)
    if enabled and not configured:
        raise ValueError("real motion requires speed and timing limits")
    timeout_ms = profile.get("servo_call_timeout_ms")
    if timeout_ms is not None and (type(timeout_ms) is not int or not 0 < timeout_ms <= PERIOD_MS):
        raise ValueError("SDK call timeout must fit in one Navi period")
    raw = descriptor(profile)
    upper = raw["limits"]["upper"]
    clamped = (profile.get("servo_max_linear_m_s", upper[0]) > upper[0]
               or profile.get("servo_max_angular_rad_s", upper[5]) > upper[5])
    return raw, enabled, timeout_ms, clamped, configured


def descriptor(config):
    def limit(key, default):
        return positive_number(config.get(key, default), key)

    obs_limit = config.get("servo_max_obs_age_ms", OBS_CAP_MS)
    if type(obs_limit) is not int or not PERIOD_MS < obs_limit <= OBS_CAP_MS:
        raise ValueError("observation limit must cover one Navi period and stay within the policy ceiling")
    # The existing translation and turn caps are ceilings, not servo calibration.
    vx = min(limit("servo_max_linear_m_s", 0.1), MAX_LINEAR_M_S,
             limit("chassis_max_linear_m_s", MAX_LINEAR_M_S), limit("relative_max_linear_m_s", 0.3))
    wz = min(limit("servo_max_angular_rad_s", 0.25),
             math.radians(min(MAX_ANGULAR_DEG_S, limit("chassis_max_angular_deg_s", MAX_ANGULAR_DEG_S))),
             math.radians(limit("relative_max_angular_deg_s", 30)))
    raw = {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "base_link",
        "groups": [{"name": "base", "resource": "base", "offset": 0, "count": 6}],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"}, "force_torque": None,
        "limits": {"lower": [0, 0, 0, 0, 0, -wz], "upper": [vx, 0, 0, 0, 0, wz],
                   "max_delta_per_step": [LINEAR_ACCEL / HZ, 1e-6, 1e-6, 1e-6, 1e-6,
                                          ANGULAR_ACCEL / HZ], "zero_immediate": True},
        "rate": {"expected_hz": HZ, "max_hz": HZ, "watchdog_ms": COMMAND_CAP_MS,
                 "max_command_ttl_ms": COMMAND_CAP_MS, "max_obs_age_ms": obs_limit},
    }
    parse_descriptor(raw)
    return raw


def fresh(sample, now):
    try:
        stamps = sample["sample_timestamps_ms"]
        measured = (sample["position"][0], sample["position"][1], sample["rpy"][2],
                    sample["velocity"][0], sample["velocity"][1], sample["yaw_speed"])
        return (sample["available"] is True
                and all(type(v) in (int, float) and math.isfinite(v) for v in measured)
                and all(0 <= now - stamps[k] <= FRESH_S * 1000 for k in ("pose", "speed")))
    except (TypeError, KeyError, IndexError, OverflowError):
        return False


def stationary(read, timeout=2.5, *, cancel=None):
    """Require new speed AND pose observations across a quiet interval after release."""
    start = time.time() * 1000
    end = time.monotonic() + timeout
    anchor = None
    while time.monotonic() < end:
        if cancel is not None and cancel.is_set():
            return False
        sample = read()
        if (not fresh(sample, time.time() * 1000)
                or min(sample["sample_timestamps_ms"].values()) <= start
                or any(v != 0 for v in (*sample["velocity"][:2], sample["yaw_speed"]))):
            anchor = None
        else:
            stamps = sample["sample_timestamps_ms"]
            x, y = sample["position"][:2]
            yaw = sample["rpy"][2]
            if (anchor is None or math.hypot(x - anchor[0], y - anchor[1]) > AT_REST_M
                    or abs(math.remainder(yaw - anchor[2], math.tau)) > AT_REST_RAD):
                anchor = x, y, yaw, max(stamps.values()), time.monotonic()
            elif (min(stamps.values()) - anchor[3] >= AT_REST_S * 1000
                  and time.monotonic() - anchor[4] >= AT_REST_S):
                return True
        time.sleep(0.04)
    return False


def open_interlock(directory):
    """Own the durable marker for this driver lifetime. Any nonempty file blocks motion."""
    path = directory / "navi.pending"
    flags = os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK
    marker = os.fdopen(os.open(path, flags, 0o600), "r+b", buffering=0)
    try:
        fcntl.flock(marker, fcntl.LOCK_EX | fcntl.LOCK_NB)
        info = os.fstat(marker.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
            raise OSError("invalid interlock file")
        # Persist the directory entry before the first possible acquisition.
        fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        return marker
    except BaseException:
        marker.close()
        raise


class HeliosBaseServo:
    PREFIX = "base_servo"

    def __init__(self, config, namespace, ros2, relative, odometry, *, state_dir=Path("/var/lib/helios-teach")):
        self.config_error = None
        self.stop_grace_s = stop_grace(config)
        try:
            self.raw, self.enabled, self.call_timeout_ms, self.limits_clamped, self.configured = deployment(config)
        except (ValueError, OverflowError):
            self.call_timeout_ms = None
            self.limits_clamped = self.configured = False
            self.config_error = (f"check servo speed limits, servo_call_timeout_ms (1..{PERIOD_MS}) "
                                 f"and servo_max_obs_age_ms "
                                 f"({PERIOD_MS} < integer <= {OBS_CAP_MS}); real motion disabled")
            self.raw, self.enabled = descriptor({k: v for k, v in config.items() if not k.startswith("servo_")}), False
        if self.enabled and (self.stop_grace_s is None or self.stop_grace_s < MIN_STOP_GRACE_S):
            self.config_error = f"servo_stop_grace_s must be >= {MIN_STOP_GRACE_S}; real motion disabled"
            self.enabled = False
        self.host = config.get("odometry_sdk_host")
        self.port = str(config.get("odometry_sdk_port", 9003))
        if self.enabled and not self.host:
            self.config_error = "odometry SDK host required for real motion"
            self.enabled = False
        self.namespace, self.ros2 = namespace, ros2
        self.relative, self.read = relative, odometry.payload
        self.base = relative.base
        self._notify = partial(acp_notify, tool=self.PREFIX)
        self.lock = threading.Condition()
        self.node = self.sub = self.thread = None
        self.cancel = threading.Event()
        self.resting = None
        self.closing = False
        self.shutdown_ok = False
        self.want_idle = True
        self.state, self.dry = "idle", True
        self.topic = os.environ.get("HELIOS_SERVO_NAVI_TOPIC") or config.get("servo_navi_topic", TOPIC)
        if (not isinstance(self.topic, str) or len(self.topic) > 240
                or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", self.topic)):
            self.config_error = "servo_navi_topic requires an absolute ROS topic"
            self.enabled, self.topic = False, TOPIC
        self.writes = 0
        self.fault = self.last = self.zeroed = self.released = self.confirmed = None
        self.stop_basis = self.recovery_error = None
        self.retry_id = None
        self._reset_stats()
        self.output = ZERO
        self.deadline = 0.
        self.sink = None
        self.last_seq = -1
        self.marker = None
        try:
            self.marker = open_interlock(state_dir)
            if not os.fstat(self.marker.fileno()).st_size:
                return
            self.stop_basis = "restart"
        except OSError:
            self.enabled = False
            self.config_error = "cannot exclusively open persistent Navi interlock"
            self.stop_basis = "storage_error"
        # Restore the same reservation even if the new deployment is disarmed.
        print(f"[base_servo] Navi interlock ({self.stop_basis}) blocks base_drive and loco_relative_move", flush=True)
        self.relative.reserve_servo(self.cancel, interlocked=True)
        self.cancel.set()
        self.state, self.fault = "error", "stop_unconfirmed"
        self.dry = self.confirmed = False

    def _set_pending(self, pending):
        try:
            if os.fstat(self.marker.fileno()).st_nlink != 1:
                raise OSError("interlock file removed or linked")
            self.marker.truncate(1 if pending else 0)
            os.fsync(self.marker.fileno())
        except (OSError, ValueError):  # A closed file also invalidates the interlock.
            self.enabled = False
            self.config_error = "cannot persist Navi interlock"
            self.state, self.fault = "error", "stop_unconfirmed"
            self.stop_basis, self.confirmed = "storage_error", False
            return False
        return True

    def _reset_stats(self):
        self.sdk_peak_ms = {}
        self.received = self.accepted = self.rejected = self.dropped = 0
        self.peak_obs_age_ms = self.first_rejection = None
        self.obs_drops = 0

    def get_tool(self):
        # Agent Core splits this list into model tools. The canvas dispatches
        # directly. Never ask a model to attest to site conditions.
        actions = {
            "pause": ([], "暂停伺服，按动作编号等待完成。空跑仅结束会话，实控核对停车与交权"),
            "info": ([], "只读会话状态与帧统计。error 表示会话故障，另查 stop_confirmed、zero_accepted 和 released 判断停车与交权"),
        }
        schema = action_schema(actions, {
            "input_topic": {"type": "string", "enum": [self.topic], "description": "部署指定的 Navi 底盘话题"},
            "input_topics": {"type": "array", "items": {"type": "string", "enum": [self.topic]}, "maxItems": 1},
            "dry_run": {"type": "boolean", "default": True, "description": "启动时仅校验，不控制底盘"},
            "confirm_motion": {"type": "boolean", "description": "现场人员确认本次实控启动或恢复"},
            "confirm_controlled_shutdown": {
                "type": "boolean",
                "description": "现场已限制强制移除、重部署和短超时停服，核实受控关闭与底盘独立失联停车"},
            "confirm_exclusive": {"type": "boolean", "description": "retry_stop 前人工核实本次排他停车"},
            "confirm_control_free": {"type": "boolean", "description": "recover 前人工核实控制权空闲"}})
        # The raw MCP schema also covers canvas and operator calls. Only the
        # two actions in x-action-params become Agent Core model tools.
        schema["properties"]["action"]["enum"].extend(["start", "stop", "resume", "retry_stop", "recover"])
        # Operator recovery uses the raw MCP call and polls info by retry_id.
        # No split model action or ACP pending entry exists for that path.
        schema["x-action-params"]["info"]["readOnly"] = True
        schema.update({
            "x-resource": "base", "x-is-dangerous": True,
            "x-completion": {"actions": ["pause", "stop"], "timeout": SERVO_STOP_WAIT_S + 15},
            "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                        "on_interrupt_all": {"action": "pause"}}})
        card = tool(self.PREFIX, "actuator", "执行官方 Navi 连续速度，前进 m/s、偏航 rad/s，默认空跑。",
                    schema, topic_in=[{"format": "control/velocity", "default_topic": self.topic}])
        card["control_interface"] = copy.deepcopy(self.raw)
        return card

    def start(self):
        # Bundle bootstrap must never arm, subscribe or open a vendor client.
        pass

    def response_sent(self, action_id):
        self.base.response_sent(action_id)

    def begin_shutdown(self):
        # Block admission and signal the worker before the bundle drains the arm.
        with self.lock:
            self.closing = True
            self.want_idle = True
            self.cancel.set()

    def stop(self):
        self.begin_shutdown()
        with self.lock:
            thread = self.thread
            # Budget 25 s for stop_only, 2.5 s for feedback and the remaining
            # 2.5 s for launch and cleanup. A timeout never counts as success.
            timeout = RETRY_TIMEOUT_S + 5 if self.retry_id else ADMIT_WAIT_S + CLEANUP_WAIT_S + 4
        started = time.monotonic()
        try:
            if thread:
                thread.join(timeout=timeout)
            with self.lock:
                # Read-only recover runs on the request thread and shares the join budget.
                remaining = max(0., started + timeout - time.monotonic())
                if (thread and thread.is_alive()) or not self.lock.wait_for(
                        lambda: self.state != "stopping", timeout=remaining):
                    raise RuntimeError("base_servo stop unconfirmed; operation still in progress")
                if self.marker:
                    self.marker.close()
                if self.confirmed is False:
                    raise RuntimeError("base_servo stop unconfirmed; verify physical stop and control ownership on site")
        finally:
            # All callbacks run concurrently. Bound the entire servo shutdown to
            # its service allocation, including a missing response hook or stalled POST.
            left = started + SERVO_STOP_WAIT_S - time.monotonic()
            drained = self.base.drain_stops(max(0., min(10., left)))
            if not drained:
                print("[base_servo] ACP shutdown deadline expired", flush=True)
        if not drained:
            raise RuntimeError("base_servo ACP stop callbacks still in progress")
        # DriverBundle logs stop exceptions and continues cleaning up other plugins.
        # Only a completed stop may report success to this driver's entry point.
        self.shutdown_ok = True

    def _info(self):
        stopping = self.cancel.is_set() and self.state in ("loading", "ready")
        return {"state": "stopping" if stopping else self.state, "input_topic": self.topic, "dry_run": self.dry,
                "topic_in": [{"topic": self.topic, "format": "control/velocity"}] if self.sub is not None else [],
                "config_error": self.config_error,
                "motion_enabled": self.enabled, "control_interface": copy.deepcopy(self.raw),
                "servo_stop_grace_s": self.stop_grace_s,
                "limits_profile": "configured" if self.configured else "dry_run",
                "limits_clamped": self.limits_clamped,
                "last_seq": self.last_seq,
                "received": self.received, "accepted": self.accepted,
                "dropped": self.dropped, "rejected": self.rejected,
                "peak_obs_age_ms": self.peak_obs_age_ms, "obs_drops": self.obs_drops,
                "first_rejection": copy.copy(self.first_rejection),
                "last": copy.copy(self.last), "output": list(self.output), "error": self.fault,
                "acknowledged_writes": self.writes,
                "servo_call_timeout_ms": self.call_timeout_ms, "sdk_peak_ms": self.sdk_peak_ms.copy(),
                "stop_basis": self.stop_basis, "recovery_error": self.recovery_error, "retry_id": self.retry_id,
                "remaining_ms": max(0, int((self.deadline - time.monotonic()) * 1000)),
                "zero_accepted": self.zeroed, "released": self.released, "stop_confirmed": self.confirmed}

    def _subscribe(self, session):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        self.node = Node("helios_base_servo", namespace=self.namespace, context=self.ros2.ctx_core)
        self.ros2.executor_core.add_node(self.node)
        self.sub = self.node.create_subscription(
            String, self.topic, lambda msg: self._receive(msg.data, session), qos_profile_sensor_data)

    def _detach(self, cleanup):
        # Swap under the session lock. Executor teardown may wait on a
        # callback taking that lock, so run it after unlocking (LIFO).
        if self.node is not None:
            cleanup.callback(self.node.destroy_node)
            cleanup.callback(self.ros2.executor_core.remove_node, self.node)
        self.node = self.sub = None

    def _hold(self):
        self.output = ZERO
        self.deadline = 0.
        self.sink.rebase(ZERO)
        self.pending = None

    def _reset(self):
        self.first_seq = self.last_seq + 1
        self.first_frame_deadline = time.monotonic() + 3
        self.sink = ControlSink(
            self.raw, lambda *_: None, on_watchdog=self._hold, on_abort=self._hold,
            hold_on_command_expiry=True, require_live_lease=True, require_observation=True,
            max_ttl_ms=COMMAND_CAP_MS, future_tolerance_ms=30, min_stamp_ms=time.time() * 1000)
        self._hold()
        self.next_frame = 0.

    def _check_target(self, frame):
        if frame.get("source") != "mcp__actucore__navi":
            raise ValueError("unexpected source: only ActuCore Navi base commands are supported")
        for key in frame:
            if key not in NAVI_FIELDS:
                label = key if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]{0,47}", key) else "<invalid>"
                raise ValueError(f"unsupported Navi field: {label}")
        # Core passes the descriptor through unchanged. Navi echoes it every 50 commands.
        if "control_interface" in frame and frame["control_interface"] != self.raw:
            raise ValueError("expected negotiated Navi base command")
        # ControlSink checks its output after step clamping. Reject unsupported
        # raw requests before queuing, using the very same negotiated bounds.
        values = frame.get("values")
        desc = self.sink.descriptor
        if (not isinstance(values, list) or len(values) != desc.dof
                or not all(type(v) in (int, float) and lo <= v <= hi
                           for v, lo, hi in zip(values, desc.lower, desc.upper))):
            raise ValueError("unsupported Helios twist request")
        stamp = frame.get("obs_stamp_ms")
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            raise ValueError("finite obs_stamp_ms required")

    def _receive(self, data, session):
        with self.lock:
            if session is not self.cancel or session.is_set() or self.state != "ready":
                return
            self.received += 1
            try:
                frame = json.loads(data) if len(data) <= 65536 else None
                if not isinstance(frame, dict):
                    raise TypeError("expected Navi command")
                self._check_target(frame)
                # The sink owns replay checks within this session. Only the
                # pre-resume floor and the not-yet-submitted slot live here.
                seq = frame.get("seq")
                if type(seq) is not int or seq < 0:
                    raise ValueError("invalid sequence")
                if seq < self.first_seq:
                    return self._discard(Verdict.DROPPED, "pre-resume sequence")
                self._tick(flush=False)
                if session.is_set():
                    return
                nonzero = any(frame["values"])
                if nonzero and self.pending is not None and seq <= self.pending["seq"]:
                    return self._discard(Verdict.DROPPED, "out-of-order queued command")
                if nonzero and time.monotonic() < self.next_frame:
                    # Only the latest sample survives a burst. Revalidate at use, never
                    # extend its TTL or give a queued nonzero command priority over zero.
                    self.pending = frame
                    return
                self._submit(frame)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                self._discard(Verdict.REJECTED, str(exc))

    def _discard(self, verdict, reason):
        self.last = {"verdict": verdict.value, "reason": reason[:160]}
        if verdict is Verdict.DROPPED:
            self.dropped += 1
            return
        self.rejected += 1
        if self.first_rejection is None:
            self.first_rejection = self.last

    def _submit(self, frame):
        # Navi needs a full frame of observation margin at dequeue. ControlSink
        # accepts shorter leases and remains the sole owner of actual expiry.
        if any(frame["values"]):
            self.pending = None  # A newer sample supersedes the slot even if it is too old to drive.
            age = int(time.time() * 1000) - frame["obs_stamp_ms"]
            if self.peak_obs_age_ms is None or age > self.peak_obs_age_ms:
                self.peak_obs_age_ms = age
            limit = self.sink.descriptor.max_obs_age_ms
            if limit - age <= PERIOD_MS:
                self.obs_drops += 1
                self._discard(Verdict.DROPPED, f"observation age {age:g} ms, need >{PERIOD_MS} ms left of {limit} ms")
                return
        result = self.sink.submit(frame)
        if not result.applied:
            self._discard(result.verdict, result.reason)
            return
        self.last = {"verdict": result.verdict.value, "reason": result.reason}
        self.pending = None
        self.accepted += 1
        self.last_seq = frame["seq"]
        self.output = result.values
        self.deadline = result.expires_at_ms / 1000 if any(self.output) else 0.
        # Pace against the prior slot. Scheduling from every late SDK poll
        # accumulates jitter until perfectly regular Navi commands expire.
        # Never bank missed slots or extend the lease issued by ControlSink.
        now = int(time.monotonic() * 1000)
        slot = round(self.next_frame * 1000)
        if not self.deadline or not slot or now - slot >= PERIOD_MS:
            slot = now
        self.next_frame = (slot + PERIOD_MS) / 1000

    def _tick(self, *, flush=True):
        if not self.dry and not self.accepted and time.monotonic() >= self.first_frame_deadline:
            self.fault = "no_command"
            self.cancel.set()
            return
        moving = bool(self.deadline)
        outcome = self.sink.tick()
        if outcome and not self.dry and self.accepted:
            if moving and not self.fault:
                self.fault = "command_expired"
            self.cancel.set()
        if outcome and moving:
            self.last = {"verdict": "hold", "reason": outcome.reason}
        if flush and self.pending and not self.cancel.is_set() and time.monotonic() >= self.next_frame:
            frame, self.pending = self.pending, None
            self._submit(frame)

    def _recover(self, action, args):
        with self.lock:
            restart = self.stop_basis == "restart"
            if (self.closing or self.state != "error" or self.confirmed is not False or self.dry
                    or (not self.enabled and not restart) or (self.thread and self.thread.is_alive())):
                return {"state": "error", "error": "requires a finished, unconfirmed live session"}
            if action == "retry_stop":
                if restart:
                    return {"state": "error", "error": "verify stop and free ownership on site before recover"}
                if self.fault != "stop_unconfirmed" or args.get("confirm_exclusive") is not True:
                    return {"state": "error", "error": "requires stop_unconfirmed and verified exclusive access"}
                retry_id = uuid4().hex
                try:
                    self.thread = threading.Thread(target=self._retry_stop, daemon=True)
                    self.thread.start()
                except (RuntimeError, OSError) as exc:
                    self.thread = None
                    return {"state": "error", "error": type(exc).__name__}
                # _finish_recovery takes this same lock before publishing a result.
                if self.stop_basis == "at_rest":
                    # A previous rest sample cannot authorize recovery after a new stop attempt.
                    self.stop_basis = None
                self.retry_id = retry_id
                self.recovery_error = None
                self.state = "stopping"
                return {"state": "stopping", "retry_id": retry_id}
            refused = self.stop_basis == "refused" and not self.writes
            if args.get("confirm_control_free") is not True or not (restart or refused or self.stop_basis == "at_rest"):
                return {"state": "error", "error": "requires restart, refusal or at_rest and verified free ownership"}
            self.retry_id = self.recovery_error = None
            self.state = "stopping"  # Serialize read-only checks with retries and new sessions.
        return self._finish_recovery("refused" if refused else "verified_free")

    def _retry_stop(self):
        # If both receipts survived, only the fresh stop observation needs retrying.
        basis = "released" if self.zeroed is True and self.released is True else None
        error = None
        if not basis:
            try:
                basis = self._stop_only()
            except Exception as exc:  # noqa: BLE001 - preserve interlock on any worker failure
                error = type(exc).__name__
        self._finish_recovery(basis, error)

    def _finish_recovery(self, basis, error=None):
        try:
            if basis and not stationary(self.read):
                error = "stationary_feedback_required"
        except Exception as exc:  # noqa: BLE001 - feedback failures must leave recovery retryable
            error = type(exc).__name__
        with self.lock:
            if basis == "released":
                self.zeroed = self.released = True
            elif basis == "at_rest":
                # The SDK did not acknowledge both operations. Rest alone cannot prove ownership.
                self.zeroed = self.released = None
                error = error or "verify_control_free"
            if basis in ("released", "at_rest"):
                self.stop_basis = basis
            if error or not basis:
                self.state = "error"
                self.recovery_error = error or "stop_only_failed"
            elif self._set_pending(False):
                self.relative.finish_servo(self.cancel)
                self.cancel = threading.Event()
                # Read-only recovery verifies free ownership without SDK stop receipts.
                self.confirmed = True if basis == "released" else None
                self.stop_basis = basis
                self.state = "idle"
                self.fault = self.recovery_error = None
            self.lock.notify_all()
            return self._info()

    def _stop_only(self):
        # No command socket or motion callback is passed to the recovery interpreter.
        reader, writer = os.pipe()
        with os.fdopen(reader, "rb", buffering=0) as results:
            with os.fdopen(writer, "wb") as out:
                proc = self._spawn(None, out.fileno())
            try:
                code = proc.wait(timeout=RETRY_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                raise
            os.set_blocking(reader, False)
            report = json.loads(results.read(4096))
        result = report["result"]
        if (code == 0 and report["status"] == "cancelled" and result.get("stop_confirmed") is True
                and result.get("stop_reason") == "stopped" and result.get("stop_basis") in ("released", "at_rest")):
            return result["stop_basis"]
        return None

    def dispatch(self, action, args):
        if action in ("recover", "retry_stop"):
            return self._recover(action, args)
        with ExitStack() as cleanup, self.lock:
            if action == "info":
                return self._info()
            if action in ("pause", "stop"):
                self.cancel.set()
                if self.sink:
                    self._hold()
                if action == "stop" and self.state == "error" and self.confirmed is not False:
                    self.fault = None
                    self.state = "idle"
                if self.state == "paused" and action == "stop":
                    self.state = "idle"
                self.want_idle = action == "stop" or self.want_idle
                if self.state not in ("ready", "loading", "stopping"):
                    return self._info()
                self.state = "stopping"
                with self.base.lock:
                    if self.closing or (not self.dry and not self.base.servo_running):
                        return {"state": "error", "error": "shutdown or recovery in progress; check base_servo.info",
                                "retry_id": self.retry_id}
                    reply = self.base.request_stop(self.cancel, self.PREFIX, action, self._notify)
                return {**self._info(), **reply}
            if action not in ("start", "resume"):
                return None
            if self.closing:
                return {"state": "error", "error": "driver shutting down"}
            try:
                if self.state != ("idle" if action == "start" else "paused"):
                    raise ValueError("stop before restarting, resume only from paused")
                if self.thread and self.thread.is_alive():
                    raise ValueError("session is still stopping")
                dry = self.dry
                if action == "start":
                    topics = args.get("input_topics", [])
                    if not isinstance(topics, list) or len(topics) > 1:
                        raise ValueError("expected one Navi topic")
                    topic = args.get("input_topic", topics[0] if topics else self.topic)
                    dry = args.get("dry_run", True)
                    if topics and topics[0] != topic:
                        raise ValueError("conflicting Navi topics")
                    if topic != self.topic:
                        raise ValueError(f"expected configured Navi input {self.topic}")
                    if type(dry) is not bool:
                        raise ValueError("dry_run must be boolean")
                if not dry:
                    if not self.enabled or args.get("confirm_motion") is not True:
                        raise ValueError(self.config_error or "requires a verified deployment and confirm_motion=true")
                    # Compose grace cannot prevent a short Core stop or forced removal.
                    # Require fresh operator confirmation on both start and resume.
                    if args.get("confirm_controlled_shutdown") is not True:
                        raise ValueError("verify controlled shutdown and set confirm_controlled_shutdown=true")
                self._begin(dry, cleanup)
                return self._info()
            except (ValueError, TypeError, RuntimeError, ImportError, OSError) as exc:
                return {"state": "error", "error": str(exc)}

    def _begin(self, dry, cleanup):
        session = threading.Event()
        self.resting = None if dry else self.relative.reserve_servo(session)
        previous = self.dry, self.last_seq
        self.dry = dry
        if self.state == "idle":
            self.last_seq = -1
        self.cancel = session
        self.writes = 0
        self.want_idle = False
        self.fault = self.confirmed = self.zeroed = self.released = self.last = None
        self.retry_id = self.stop_basis = self.recovery_error = None
        self._reset_stats()
        try:
            self._reset()
            self._subscribe(self.cancel)
            self.state = "ready" if self.dry else "loading"
            self.thread = threading.Thread(target=self._run, name="helios-base-servo", daemon=True)
            self.thread.start()
        except Exception:
            self.dry, self.last_seq = previous
            self.cancel.set()
            self.state = "idle"
            self.thread = None
            if not dry:
                self.relative.finish_servo(self.cancel)
            self._detach(cleanup)
            raise

    def _run(self):
        resting = None
        try:
            if self.dry:
                while not self.cancel.wait(0.01):
                    with self.lock:
                        self._tick()
            else:
                resting = self._live()
        except Exception as exc:  # noqa: BLE001 - fail closed at the thread boundary
            with self.lock:
                self.fault = "stop_unconfirmed" if self.confirmed is False else type(exc).__name__
        finally:
            with ExitStack() as cleanup, self.lock:
                self.cancel.set()
                self._hold()
                if not self.dry and self.confirmed is not False:
                    self._set_pending(False)  # Storage failure marks the stop unconfirmed.
                if self.confirmed is False or self.fault:
                    self.state = "error"
                else:
                    self.state = "idle" if self.want_idle else "paused"
                if self.dry:
                    with self.base.lock:
                        self.base.settle(self.cancel, {"state": self.state, "error": self.fault, "dry_run": True,
                                                      "stop_confirmed": None, "stopped": False})
                else:
                    self.relative.finish_servo(self.cancel, resting, confirmed=self.confirmed,
                                               state=self.state, fault=self.fault)
                self._detach(cleanup)
            if self.fault:
                print(f"[base_servo] {self.fault} zero={self.zeroed} released={self.released} "
                      f"stop_confirmed={self.confirmed}", flush=True)

    def _live(self):
        if not stationary(self.read, cancel=self.cancel):
            with self.lock:
                if not self.cancel.is_set():
                    self.fault = "stationary_feedback_required"
            return
        # A crash anywhere after this point must leave the next driver locked.
        with self.lock:
            if self.cancel.is_set() or not self._set_pending(True):
                return
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        with parent, child:
            # Keep the terminal report independent of late sends on the command
            # socket. Like relative_move, use a single small write to a result pipe.
            result_r, result_w = os.pipe()
            with os.fdopen(result_r, "rb", buffering=0) as results:
                with os.fdopen(result_w, "wb") as writer:
                    proc = self._spawn(child, writer.fileno())
                child.close()
                try:
                    fallback = self._exchange(parent, proc)
                finally:
                    parent.close()  # Never supply another command while draining the report pipe.
                    try:
                        # Keep the report pipe open for release after a possible
                        # acquire. The short wait only applies before admission.
                        code = proc.wait(timeout=CLEANUP_WAIT_S if self.confirmed is False else 0.5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        code = proc.wait()
                os.set_blocking(result_r, False)
                data = results.read(512) if code == 0 else None
        with self.lock:
            reason, zeroed, released, resting, stats = json.loads(data) if data else (*fallback, None, {})
            # ACKs travel on the next pull. The final report also counts the
            # last accepted write if the worker stopped before another pull.
            self.writes = max(self.writes, stats.pop("writes", 0))
            self.sdk_peak_ms = stats
            if reason == "not_admitted" and not self.cancel.is_set():
                self.fault = "preflight_refused"
            self.cancel.set()
            self._hold()
            self.state = "stopping"
            self.zeroed, self.released = zeroed, released
            if reason == "not_admitted":
                self.confirmed = None  # The worker exited before calling the acquire API.
                return
            if reason == "control_refused":
                # A retry can end on stale feedback or drift after an explicit
                # refusal. Keep that cause separate from the worker evidence.
                self.stop_basis = "refused"
                self.fault = self.fault or reason
                return
            if reason != "stopped" and not self.fault:
                self.fault = reason
            if self.confirmed is not False:
                return
            if zeroed is not True or released is not True:
                self.fault = "stop_unconfirmed"
                return
            self.stop_basis = "released"
        # cancel already blocks motion. It must not cancel the independent
        # post-release proof. Keep info/stop responsive throughout this wait.
        quiet = stationary(self.read)
        with self.lock:
            self.confirmed = quiet
            if not self.confirmed:
                self.fault = "stop_unconfirmed"
            elif not self.fault:
                return resting

    def _spawn(self, child, result_fd):
        caps = self.raw["limits"]["upper"]
        args = ["/opt/sdk-python/bin/python3.12", "-P", str(Path(__file__).with_name("base_servo_worker.py"))]
        if child is None:
            args.extend(["stop_only", self.host, self.port, str(result_fd)])
            fds = (result_fd,)
        else:
            args.extend([str(child.fileno()), self.host, self.port, str(caps[0]), str(caps[5]),
                         str(self.call_timeout_ms), str(result_fd)])
            fds = (child.fileno(), result_fd)
        return subprocess.Popen(args, pass_fds=fds, env={
            # stop_only must not inherit wake notices from a previous motion.
            **os.environ, RESTING_ENV: json.dumps(self.resting if child is not None else None),
            "PYTHONPATH": os.pathsep.join(("/opt/vmr-sdk/lib", str(DRIVER_ROOT))),
            "LD_LIBRARY_PATH": "/opt/vmr-sdk/lib"})

    def _exchange(self, channel, proc):
        # The worker requests each sample, so a slow SDK cannot build a queue.
        # Allow for interpreter startup, SDK connection and first health sample.
        # After admission each retry has its own handshake, not a longer lease.
        until = time.monotonic() + 6
        anchor = None
        while time.monotonic() < until:
            # A queued frame can become due between SDK pulls. Waiting for the
            # next pull may miss the previous command's expiry by a few ms.
            # This timer only advances the sink. Only a worker pull can send.
            wait = 0.05
            with self.lock:
                if self.state == "ready" and self.pending and not self.cancel.is_set():
                    wait = min(wait, max(.001, self.next_frame - time.monotonic()))
            try:
                channel.settimeout(wait)
                message = channel.recv(512)
            except TimeoutError:
                if proc.poll() is not None:
                    break
                with self.lock:
                    if self.state == "ready" and not self.cancel.is_set():
                        self._tick()
                continue
            except OSError:
                break
            if message not in (b"admit", b"tick", b"ack"):
                break
            # Feedback may take time. Stop must not queue behind it, and a
            # failed read must still allow the worker to return both receipts.
            try:
                sample = None if self.cancel.is_set() else self.read()
            except Exception:  # noqa: BLE001 - treat failed feedback as unavailable
                sample = None
            with self.lock:
                moving = False
                if not self.cancel.is_set():
                    if not fresh(sample, time.time() * 1000):
                        self.fault = "stale_feedback"
                        self.cancel.set()
                    else:
                        moving = any((*sample["velocity"][:2], sample["yaw_speed"]))
                # Also check the first pull AFTER a slow grant, before ready.
                if not self.cancel.is_set() and self.state == "loading":
                    x, y = sample["position"][:2]
                    yaw = sample["rpy"][2]
                    anchor = anchor or (x, y, yaw)
                    if (moving or math.hypot(x - anchor[0], y - anchor[1]) > AT_REST_M
                            or abs(math.remainder(yaw - anchor[2], math.tau)) > AT_REST_RAD):
                        self.fault = "stationary_feedback_required"
                        self.cancel.set()
                if message == b"admit":
                    if not self.cancel.is_set():
                        self.confirmed = False  # A lost acquire reply is ambiguous.
                    packet = not self.cancel.is_set()
                else:
                    if message == b"ack":
                        self.writes += 1  # Each ack requests the next sample.
                    if not self.cancel.is_set() and self.state == "loading":
                        self._reset()  # Discard every frame generated during acquisition.
                        self.state = "ready"
                    if not self.cancel.is_set():
                        self._tick()
                    packet = None
                    if not self.cancel.is_set():
                        packet = [self.output[0], self.output[5], self.deadline or time.monotonic() + 0.1, moving]
                try:
                    channel.send(json.dumps(packet).encode())
                except OSError:
                    break  # Never resend. Read only the independent final report.
                if packet is None or packet is False:
                    break  # No more commands. Wait for the independent stop report.
                until = time.monotonic() + (ADMIT_WAIT_S if message == b"admit" else 1)
        if self.confirmed is None:
            return ("worker_startup_timeout" if proc.poll() is None else "worker_startup_failed"), None, None
        with self.lock:
            self.cancel.set()
            self._hold()
        return "stop_unconfirmed", None, None
