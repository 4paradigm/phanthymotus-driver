"""Guard ActuCore Navi twist commands before handing a lease to the VMR worker."""

import copy
import json
import math
import os
import re
import socket
import subprocess
import threading
import time
from pathlib import Path

from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import tool

from .chassis_move import MAX_ANGULAR_DEG_S, MAX_LINEAR_M_S
from .feedback import positive_number
from .relative_move import DRIVER_ROOT
from .relative_move_worker import (
    ANGULAR_ACCEL,
    AT_REST_M,
    AT_REST_RAD,
    AT_REST_S,
    FRESH_S,
    LINEAR_ACCEL,
)

ZERO = (0.,) * 6
HZ = 10
# Estimated ceiling of three nominal periods, not measured braking latency.
COMMAND_CAP_MS = 3 * 1000 // HZ
# ActuCore Navi _command_message: build_message plus the negotiated echo.
NAVI_FIELDS = {"schema", "source", "seq", "stamp_ms", "obs_stamp_ms", "ttl_ms",
               "priority", "mode", "dof", "values", "control_interface"}
TOPIC = "/actucore/navi/cmd"


def deployment(config):
    """An explicit opt-in must have two positive site limits. Keep the other cards usable."""
    profile = dict(config)
    flag = os.environ.get("HELIOS_SERVO_MOTION_ENABLED")
    if flag:
        profile["servo_motion_enabled"] = flag == "1"
    keys = ("servo_max_linear_m_s", "servo_max_angular_rad_s")
    for key in keys:
        value = os.environ.get("HELIOS_" + key.upper())
        if value:
            profile[key] = float(value)
    enabled = profile.get("servo_motion_enabled") is True
    if enabled and not all(key in profile for key in keys):
        raise ValueError("real motion requires explicit linear and angular limits")
    return descriptor(profile), enabled


def descriptor(config):
    def limit(key, default):
        return positive_number(config.get(key, default), key)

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
                 "max_command_ttl_ms": COMMAND_CAP_MS, "max_obs_age_ms": 500},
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


class HeliosBaseServo:
    PREFIX = "base_servo"

    def __init__(self, config, namespace, ros2, relative, odometry):
        self.config_error = None
        try:
            self.raw, self.enabled = deployment(config)
        except (ValueError, OverflowError):
            self.config_error = "invalid or missing servo speed limits; real motion disabled"
            self.raw, self.enabled = descriptor({k: v for k, v in config.items() if not k.startswith("servo_")}), False
        self.host = config.get("odometry_sdk_host")
        self.port = str(config.get("odometry_sdk_port", 9003))
        if self.enabled and not self.host:
            self.config_error = "odometry SDK host required for real motion"
            self.enabled = False
        self.namespace, self.ros2 = namespace, ros2
        self.relative, self.read = relative, odometry.payload
        self.lock = threading.RLock()
        self.node = self.sub = self.thread = None
        self.cancel = threading.Event()
        self.want_idle = True
        self.state, self.topic, self.dry = "idle", TOPIC, True
        self.writes = 0
        self.fault = self.last = self.zeroed = self.released = self.confirmed = None
        self.received = self.accepted = self.rejected = 0
        self.output = ZERO
        self.deadline = 0.
        self.sink = None
        self.last_seq = -1

    def get_tool(self):
        actions = {
            "start": (["input_topic", "input_topics", "dry_run", "confirm_motion"], "订阅 Navi 速度流，默认空跑"),
            "pause": ([], "暂停并停车释放控速"), "stop": ([], "停用订阅并停车释放控速"),
            "resume": (["confirm_motion"], "重新准入，只接受恢复后生成的帧"),
            "recover": (["confirm_control_free"], "仅在控速申请被拒后，人工核对控制权并重新检查停稳"),
            "info": ([], "查询控制描述、帧统计、停车与释放证据"),
        }
        schema = {"type": "object", "required": ["action"], "properties": {
            "action": {"type": "string", "enum": list(actions)},
            "input_topic": {"type": "string", "description": f"绝对 ROS 速度话题，缺省 {TOPIC}"},
            "input_topics": {"type": "array", "items": {"type": "string"}, "maxItems": 1,
                             "description": "画布传入的唯一底盘速度话题"},
            "dry_run": {"type": "boolean", "default": True, "description": "空跑不申请控速、不写底盘"},
            "confirm_control_free": {"type": "boolean", "description": "现场已独立核实无遗留控速且底盘静止"},
            "confirm_motion": {"type": "boolean", "description": "本次实控已核实独占、失联保护和现场急停"}},
            "x-action-params": {k: {"params": p, "description": d} for k, (p, d) in actions.items()},
            "x-resource": "base", "x-is-dangerous": True,
            "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                        "on_interrupt_all": {"action": "pause"}}}
        card = tool(self.PREFIX, "actuator", "执行官方 Navi 连续速度，前进 m/s、偏航 rad/s，默认空跑。",
                    schema, topic_in=[{"format": "control/velocity", "default_topic": TOPIC}])
        card["control_interface"] = copy.deepcopy(self.raw)
        return card

    def start(self):
        # Bundle bootstrap must never arm, subscribe or open a vendor client.
        pass

    def stop(self):
        self.dispatch("stop", {})
        if self.thread:
            self.thread.join(timeout=9)
            if self.thread.is_alive() or self.confirmed is False:
                raise RuntimeError("base_servo stop unconfirmed; verify physical stop and control ownership on site")

    def _info(self):
        stopping = self.cancel.is_set() and self.state in ("loading", "ready")
        return {"state": "stopping" if stopping else self.state, "input_topic": self.topic, "dry_run": self.dry,
                "topic_in": [{"topic": self.topic, "format": "control/velocity"}] if self.sub is not None else [],
                "config_error": self.config_error,
                "motion_enabled": self.enabled, "control_interface": copy.deepcopy(self.raw),
                "last_seq": self.last_seq,
                "received": self.received, "accepted": self.accepted, "rejected": self.rejected,
                "last": self.last, "output": list(self.output), "error": self.fault,
                "acknowledged_writes": self.writes,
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

    def _detach(self):
        if self.node is not None:
            self.ros2.executor_core.remove_node(self.node)
            self.node.destroy_node()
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
        # No extensions on this input: in particular, never execute a preview
        # or a differently routed stream. Navi echoes our negotiated descriptor.
        if (frame.keys() - NAVI_FIELDS or frame.get("source") != "mcp__actucore__navi"
                or frame.get("control_interface", self.raw) != self.raw):
            raise ValueError("expected negotiated Navi base command")
        # The wire contract forbids requesting reverse, lateral motion or speeds
        # beyond the negotiated caps even when a step clamp could mask them.
        values = frame.get("values")
        desc = self.sink.descriptor
        if (not isinstance(values, list) or len(values) != desc.dof
                or values[1:5] != [0, 0, 0, 0] or not 0 <= values[0] <= desc.upper[0]
                or not desc.lower[5] <= values[5] <= desc.upper[5]):
            raise ValueError("unsupported Helios twist request")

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
                if type(seq) is not int or seq < self.first_seq:
                    raise ValueError("invalid or pre-resume sequence")
                self._tick(flush=False)
                if session.is_set():
                    return
                nonzero = any(frame["values"])
                if nonzero and self.pending is not None and seq <= self.pending["seq"]:
                    raise ValueError("out-of-order queued command")
                if nonzero and time.monotonic() < self.next_frame:
                    # Only the latest sample survives a burst. Revalidate at use, never
                    # extend its TTL or give a queued nonzero command priority over zero.
                    self.pending = frame
                    return
                self._submit(frame)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                self.rejected += 1
                self.last = {"verdict": "rejected", "reason": str(exc)[:160]}

    def _submit(self, frame):
        result = self.sink.submit(frame)
        self.last = {"verdict": result.verdict.value, "reason": result.reason}
        if not result.applied:
            self.rejected += 1
            return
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
        period = 1000 // HZ
        if not self.deadline or not slot or now - slot >= period:
            slot = now
        self.next_frame = (slot + period) / 1000

    def _tick(self, *, flush=True):
        if not self.dry and not self.accepted and time.monotonic() >= self.first_frame_deadline:
            self.fault = "no_command"
            self.cancel.set()
            return
        moving = bool(self.deadline)
        outcome = self.sink.tick()
        if outcome and not self.dry and self.accepted:
            self.fault = "command_expired" if moving else None
            self.cancel.set()
        if outcome and moving:
            self.last = {"verdict": "hold", "reason": outcome.reason}
        if flush and self.pending and not self.cancel.is_set() and time.monotonic() >= self.next_frame:
            frame, self.pending = self.pending, None
            self._submit(frame)

    def _recover(self, args):
        # Only a final refusal report proves that drive() never ran. Neither a
        # lost report nor a failed zero/release can use this read-only path.
        with self.lock:
            if (args.get("confirm_control_free") is not True or self.state != "error"
                    or self.fault != "control_refused" or self.confirmed is not False
                    or self.writes or self.thread.is_alive()):
                return {"state": "error", "error": "requires refused control and verified free ownership"}
            session = self.cancel
        # Bound this synchronous MCP call separately from motion shutdown.
        # The full AT_REST_S interval of new observations is still required.
        quiet = stationary(self.read, timeout=2.)
        with self.lock:
            if not quiet or self.cancel is not session or self.state != "error":
                return {"state": "error", "error": "stationary feedback in the same session required"}
            self.relative.release_servo(session)
            self.confirmed = self.fault = None  # No motion session, no fabricated release ack.
            self.state = "idle"
            return self._info()

    def dispatch(self, action, args):
        if action == "recover":
            return self._recover(args)
        with self.lock:
            if action == "info":
                return self._info()
            if action in ("pause", "stop"):
                self.cancel.set()
                if self.sink:
                    self._hold()
                if self.state == "error" and self.confirmed is not False:
                    self.state = "idle"
                if self.state in ("ready", "loading", "stopping"):
                    self.state = "stopping"
                elif self.state == "paused" and action == "stop":
                    self.state = "idle"
                self.want_idle = action == "stop" or self.want_idle
                return self._info()
            if action not in ("start", "resume"):
                return None
            try:
                if self.state != ("idle" if action == "start" else "paused"):
                    raise ValueError("stop before restarting, resume only from paused")
                if self.thread and self.thread.is_alive():
                    raise ValueError("session is still stopping")
                topic, dry = self.topic, self.dry
                if action == "start":
                    topics = args.get("input_topics", [])
                    if not isinstance(topics, list) or len(topics) > 1:
                        raise ValueError("expected one Navi topic")
                    topic = args.get("input_topic", topics[0] if topics else TOPIC)
                    dry = args.get("dry_run", True)
                    if topics and topics[0] != topic:
                        raise ValueError("conflicting Navi topics")
                    if (not isinstance(topic, str) or len(topic) > 240
                            or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic)):
                        raise ValueError("absolute input_topic required")
                    if type(dry) is not bool:
                        raise ValueError("dry_run must be boolean")
                if not dry and (not self.enabled or args.get("confirm_motion") is not True):
                    raise ValueError(self.config_error or "requires a verified deployment and confirm_motion=true")
                self._begin(topic, dry)
                return self._info()
            except (ValueError, TypeError, RuntimeError, ImportError, OSError) as exc:
                return {"state": "error", "error": str(exc)}

    def _begin(self, topic, dry):
        session = threading.Event()
        if not dry:
            self.relative.reserve_servo(session)
        previous = self.topic, self.dry, self.last_seq
        self.topic, self.dry = topic, dry
        if self.state == "idle":
            self.last_seq = -1
        self.cancel = session
        self.writes = 0
        self.want_idle = False
        self.fault = self.confirmed = self.zeroed = self.released = self.last = None
        self.received = self.accepted = self.rejected = 0
        try:
            self._reset()
            self._subscribe(self.cancel)
            self.state = "ready" if self.dry else "loading"
            self.thread = threading.Thread(target=self._run, name="helios-base-servo", daemon=True)
            self.thread.start()
        except Exception:
            self.topic, self.dry, self.last_seq = previous
            self.cancel.set()
            self.state = "idle"
            self.thread = None
            if not dry:
                self.relative.release_servo(self.cancel)
            self._detach()
            raise

    def _run(self):
        try:
            if self.dry:
                while not self.cancel.wait(0.01):
                    with self.lock:
                        self._tick()
            else:
                self._live()
        except Exception as exc:  # noqa: BLE001 - fail closed at the thread boundary
            self.fault = "stop_unconfirmed" if self.confirmed is False else type(exc).__name__
        finally:
            with self.lock:
                self.cancel.set()
                self._hold()
                if not self.dry and self.confirmed is not False:
                    self.relative.release_servo(self.cancel)
                if self.confirmed is False or (self.fault and not self.want_idle):
                    self.state = "error"
                else:
                    self.state = "idle" if self.want_idle else "paused"
                self._detach()
            if self.fault:
                print(f"[base_servo] {self.fault} zero={self.zeroed} released={self.released} "
                      f"stop_confirmed={self.confirmed}", flush=True)

    def _live(self):
        if not stationary(self.read, cancel=self.cancel):
            if not self.cancel.is_set():
                self.fault = "stationary_feedback_required"
            return
        if self.cancel.is_set():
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
                parent.settimeout(0.05)
                try:
                    fallback = self._exchange(parent, proc)
                finally:
                    try:
                        proc.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                os.set_blocking(result_r, False)
                data = results.read(512)
        with self.lock:
            reason, zeroed, released = json.loads(data) if data else fallback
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
            # Refusal and timeout can look alike. Do not brake another owner or unlock.
            self.fault = reason
            return
        if reason != "stopped":
            self.fault = reason
        if self.confirmed is False:
            self.confirmed = zeroed is True and released is True and stationary(self.read)
            if not self.confirmed:
                self.fault = "stop_unconfirmed"

    def _spawn(self, child, result_fd):
        caps = self.raw["limits"]["upper"]
        args = ["/opt/sdk-python/bin/python3.12", "-P", str(Path(__file__).with_name("base_servo_worker.py")),
                str(child.fileno()), self.host, self.port, str(caps[0]), str(caps[5]), str(result_fd)]
        return subprocess.Popen(args, pass_fds=(child.fileno(), result_fd), env={
            **os.environ, "PYTHONPATH": os.pathsep.join(("/opt/vmr-sdk/lib", str(DRIVER_ROOT))),
            "LD_LIBRARY_PATH": "/opt/vmr-sdk/lib"})

    def _exchange(self, channel, proc):
        # The worker requests each sample, so a slow SDK cannot build a queue.
        # Allow for interpreter startup, SDK connection and first health sample.
        # After admission each retry has its own handshake, not a longer lease.
        until = time.monotonic() + 6
        anchor = None
        while time.monotonic() < until:
            try:
                message = channel.recv(512)
            except TimeoutError:
                if proc.poll() is not None:
                    break
                continue
            except OSError:
                break
            if message not in (b"admit", b"tick", b"ack"):
                break
            with self.lock:
                moving = False
                if not self.cancel.is_set():
                    sample = self.read()
                    if not fresh(sample, time.time() * 1000):
                        self.fault = "stale_feedback"
                        self.cancel.set()
                    else:
                        moving = any((*sample["velocity"][:2], sample["yaw_speed"]))
                if message == b"admit":
                    if not self.cancel.is_set():
                        x, y = sample["position"][:2]
                        yaw = sample["rpy"][2]
                        anchor = anchor or (x, y, yaw)
                        if (moving or math.hypot(x - anchor[0], y - anchor[1]) > AT_REST_M
                                or abs(math.remainder(yaw - anchor[2], math.tau)) > AT_REST_RAD):
                            self.fault = "stationary_feedback_required"
                            self.cancel.set()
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
                until = time.monotonic() + 1
        if self.confirmed is None:
            return ("worker_startup_timeout" if proc.poll() is None else "worker_startup_failed"), None, None
        return "stop_unconfirmed", None, None
