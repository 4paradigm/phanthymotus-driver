"""Continuous domain-42 motus.control/1 input -> Panther body-frame Twist.

Only the isolated receiver uses FastDDS. Validation, expiry and zero-output
watchdog run on a separate local thread, independent of ROS executor progress.
Bundle startup never attaches the input or reserves the chassis.
"""
from __future__ import annotations

import copy
import json
import math
import multiprocessing as mp
import os
import queue
import re
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor

INPUT_TOPIC = "/actucore/navi/cmd"
MAX_HZ = 20.
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
MAX_TTL_MS = 500
FUTURE_TOLERANCE_MS = 50
RESUME_LOG_INTERVAL_S = 2.0
ZERO = (0.,) * 6
DRY_SESSION_WARNING = ("Dry run for this session only. The live setting is unchanged. "
                       "Robot output requires confirm=true on each live start or resume.")


class _OutputFailed(RuntimeError):
    """An output failure requires a stop, even if the writer raised ValueError."""


def _require_live_confirmation(args):
    if args.get("confirm") is not True:
        raise ValueError("Robot output requires operator confirmation for this call (confirm=true).")


def _instance_id(args):
    if "instance_id" not in args:
        return None
    instance = args["instance_id"]
    if not isinstance(instance, str) or not instance.strip():
        raise ValueError("instance_id must be a nonempty string")
    return instance


def _input_topic(args):
    topic = args.get("input_topic", INPUT_TOPIC)
    if "input_topics" in args:
        topics = args["input_topics"]
        if not isinstance(topics, list) or len(topics) != 1:
            raise ValueError("input_topics must contain exactly one control/velocity topic")
        if "input_topic" in args and topic != topics[0]:
            raise ValueError("input_topic and input_topics must agree")
        topic = topics[0]
    if not isinstance(topic, str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic):
        raise ValueError("input_topic must be an absolute ROS topic")
    # Keep both legacy vetoes (topic and source) until Core #562 and driver
    # #1082 are deployed and all senders require per-frame format/resource.
    if topic.endswith("/head_cmd"):
        raise ValueError("input_topic cannot use head_cmd. Connect the Navi chassis cmd port.")
    return topic


def descriptor(config, drive_config):
    def positive(key, default):
        value = config.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"base_servo.{key} must be positive and finite")
        return float(value)
    hz = positive("expected_hz", 10.)
    drive_linear = drive_config["max_linear_mps"]
    drive_angular = math.radians(drive_config["max_angular_deg_s"])
    vx = positive("max_linear_mps", drive_linear)
    wz = positive("max_angular_rad_s", drive_angular)
    if hz > MAX_HZ or vx > drive_linear or wz > drive_angular:
        raise ValueError("base_servo rate/speed exceeds Panther base limits")
    linear_step = positive("linear_acceleration_mps2", .3) / hz
    angular_step = positive("angular_acceleration_rad_s2", .6) / hz
    result = {"control_interface": "motus.control/1", "mode": "twist", "dof": 6,
              "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
              "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
              "frame": "base_link", "force_torque": None,
              "limits": {"lower": [-vx, -vx, 0., 0., 0., -wz],
                         "upper": [vx, vx, 0., 0., 0., wz],
                         "max_delta_per_step": [linear_step, linear_step, 1e-6, 1e-6, 1e-6, angular_step],
                         "zero_immediate": True},
              "groups": [{"name": "base", "offset": 0, "count": 6, "unit": "m/s", "resource": "base"}],
              "rate": {"max_hz": MAX_HZ, "expected_hz": hz, "watchdog_ms": WATCHDOG_MS,
                       "max_obs_age_ms": MAX_OBS_AGE_MS}}
    if "footprint" not in config:
        # Let Navi retain its wider fallback and degraded-mode notice.
        parse_descriptor(result)
        return result
    footprint = copy.deepcopy(config["footprint"])
    if not isinstance(footprint, dict) or "half_width" not in footprint:
        raise ValueError("base_servo footprint requires half_width")
    for key in ("half_width", "half_length", "radius", "turn_radius_m"):
        if key in footprint:
            v = footprint[key]
            if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
                raise ValueError(f"base_servo footprint {key} must be positive finite metres")
    if "radius" in footprint:
        if footprint.setdefault("turn_radius_m", footprint["radius"]) != footprint["radius"]:
            raise ValueError("base_servo footprint radius and turn_radius_m disagree")
    if footprint.get("turn_radius_m", footprint["half_width"]) < footprint["half_width"]:
        raise ValueError("base_servo turn_radius_m must cover half_width")
    result["footprint"] = footprint
    parse_descriptor(result)
    return result


def _receive(topic, domain, profile, inbox, ready, closing):
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    rclpy.init(domain_id=domain)
    node = Node("panther_base_servo_input", enable_rosout=False, start_parameter_services=False)
    def received(message):
        if len(message.data) > 65536:
            return
        try:
            item = (json.loads(message.data), time.monotonic())
        except (ValueError, TypeError):
            return
        try:
            inbox.put_nowait(item)
        except queue.Full:
            try:
                inbox.get_nowait()
            except queue.Empty:
                pass
            try:
                inbox.put_nowait(item)
            except queue.Full:
                pass
    node.create_subscription(String, topic, received, qos_profile_sensor_data)
    ready.set()
    try:
        while not closing.is_set():
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        node.destroy_node()
        rclpy.shutdown()


class BaseServoPlugin:
    name = "base_servo"

    def __init__(self, device, config, *, dry_run_only=False):
        self.device = device
        self._lock = device._base_gate
        self._lifecycle_lock = threading.RLock()
        self._raw = descriptor(config, device._cfg["plugins"]["base_drive"])
        self._descriptor = parse_descriptor(self._raw)
        self._dry_run = config.get("dry_run", True)
        self._rotate_only = config.get("rotate_only", False)
        if type(self._dry_run) is not bool or type(self._rotate_only) is not bool:
            raise ValueError("base_servo toggles must be booleans")
        self._dry_run_only = dry_run_only
        if self._dry_run_only:
            self._dry_run = True
        self._session_dry_run = False
        self._ctx = mp.get_context("spawn")
        self._process = self._inbox = self._closing = None
        self._thread = None
        self._thread_end = threading.Event()
        self._stopped = threading.Event()
        self._stopped.set()
        self._running = self._paused = self._reserved = False
        self._sink = None
        self._input = ""
        self._instance_id = None
        self._values = ZERO
        self._lease_until = 0.
        self._arm_time = 0.
        self._last_publish = self._last_apply = 0.
        self._last_output_nonzero = False
        self._pending = None
        self._zero_count = 0
        self._stop_confirmed = True
        self._error = ""
        self._last_fault = ""  # Diagnostic only, retained for this plugin's lifetime.
        self._last_command = None
        self._resume_reason = None
        self._last_resume_log = float("-inf")
        self._applied = self._holds = self._rejected = 0
        self._adapter_rejected = self._sink_submit_errors = 0

    @property
    def owns_chassis(self) -> bool:
        """Nonblocking snapshot. Hold the device's chassis gate across any handover decision."""
        return self._reserved

    @property
    def _effective_dry_run(self):
        # A stop can return while the writer still owns the chassis. Keep
        # even its final zero writes simulated until ownership is released.
        return self._dry_run or (self._session_dry_run and (self._running or self._reserved))

    def get_tool(self):
        toggles = {key: {"type": "boolean", "default": getattr(self, "_" + key)}
                   for key in ("dry_run", "rotate_only")}
        # Saved settings can be replayed. Only direct, confirmed actions may
        # request robot output, including on an explicitly enabled deployment.
        toggles["dry_run"].update(
            default=True, const=True, enum=[True],
            description="Saved settings allow dry run only. Robot output requires a confirmed operator call.")
        return {"name": self.name, "type": "actuator", "multiInstance": False,
                "description": ("Panther base servo for one Navi control/velocity input. "
                                "Live output requires per-call operator confirmation. "
                                "A plain repeat start only reports the current session. "
                                "The confirm flag is a caller assertion and does not verify identity. "
                                "Legacy mounts without explicit enablement allow dry run only."),
                "inputSchema": {"type": "object", "required": ["action"], "additionalProperties": False,
                    "properties": {"action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
                                   "instance_id": {"type": "string", "pattern": r"\S"},
                                   "input_topic": {"type": "string", "default": INPUT_TOPIC},
                                   "input_topics": {"type": "array", "minItems": 1, "maxItems": 1,
                                                    "items": {"type": "string"}},
                                   "confirm": {"type": "boolean",
                                               "description": "Operator approval for this call only. Required to turn off dry run and for each live start or resume."},
                                   **{key: {"type": "boolean"} for key in toggles}},
                    # Core replays configSchema fields and exposes x-action-params
                    # to the model. Keep confirmation out of both channels.
                    "x-action-params": {"start": {"params": ["input_topic", "input_topics"]},
                        **{a: {"params": []} for a in ("stop", "pause", "resume", "info")},
                        "config": {"params": ["rotate_only"]}},
                    "x-resource": "base", "x-is-dangerous": True, "x-hooks": {
                        "on_interrupt_motion": {"action": "pause"}, "on_interrupt_all": {"action": "pause"}}},
                "configSchema": {"type": "object", "properties": toggles, "additionalProperties": False},
                "topic_in": [{"format": "control/velocity", "default_topic": INPUT_TOPIC}],
                "control_interface": copy.deepcopy(self._raw)}

    def start(self):
        pass  # DriverBundle.start_all must never arm continuous motion.

    def stop(self):
        return self.dispatch("stop", {})

    def dispatch(self, action, args):
        with self._lifecycle_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action, args):
        try:
            if action in ("start", "resume", "config") and self._dry_run_only and args.get("dry_run") is False:
                raise ValueError("Dry run only. Set plugins.base_servo.enabled: true in the deployment and restart.")
            if action == "start":
                return self._start(args)
            if action in ("stop", "pause"):
                return self._halt(stop=action == "stop")
            with self._lock:
                if action == "resume":
                    if not self._running:
                        raise RuntimeError("start base_servo before resume")
                    if not self._paused:
                        raise RuntimeError("pause base_servo before resume")
                    if not self._stop_confirmed:
                        raise RuntimeError("previous zero-output stop is unconfirmed")
                    self._check_session(args)
                    dry_run = self._check_run_settings(args)
                    self.device.base_check_available("base_servo")
                    self.device.servo_prepare(dry_run)
                    if self._process is None or not self._process.is_alive():
                        raise RuntimeError("control input receiver exited; stop and start again")
                    self._arm(resume_reason="explicit resume")
                elif action == "config":
                    if self._reserved:
                        raise RuntimeError("pause/stop and confirm zero output before configuration")
                    updates = {key: args[key] for key in ("dry_run", "rotate_only") if key in args}
                    for key, value in updates.items():
                        if type(value) is not bool:
                            raise ValueError(f"{key} must be a boolean")
                    if updates.get("dry_run") is False:
                        _require_live_confirmation(args)
                    for key, value in updates.items():
                        setattr(self, "_" + key, value)
                    if "dry_run" in updates:
                        self._session_dry_run = False
                elif action != "info":
                    return {"state": "error", "error": "unknown action"}
                return self.info()
        except Exception as exc:
            with self._lock:
                return {"state": "error", "error": str(exc), "stop_confirmed": self._stop_confirmed}

    def _arm(self, resume_reason=None):
        self._arm_time = time.monotonic()
        # Core stamps commands in whole milliseconds. The sink's minimum is
        # inclusive, so the first unambiguous command is in the next millisecond.
        min_stamp = int(time.time() * 1000) + 1
        if self._running and self._sink is not None:
            # Pause keeps the same subscription and sequence history, including
            # when switching from dry run to actual output before resuming.
            self._sink.rearm(min_stamp_ms=min_stamp)
        else:
            self._adapter_rejected = self._sink_submit_errors = 0
            self._sink = ControlSink(
                self._descriptor, self._apply,
                on_watchdog=lambda: self._hold("watchdog hold"),
                on_abort=lambda: self._hold("watchdog stand-down"),
                clock=lambda: time.monotonic() * 1000,
                wall_clock=lambda: time.time() * 1000,
                max_ttl_ms=MAX_TTL_MS,
                future_tolerance_ms=FUTURE_TOLERANCE_MS,
                require_observation=True,
                reject_raw_bounds=True,
                min_stamp_ms=min_stamp,
                require_live_lease=True,
            )
        self._resume_reason = resume_reason
        self._sink.rebase(ZERO)
        self._paused = False
        self._reserved = True
        self._pending = None
        self._values = ZERO
        self._last_output_nonzero = False
        self._lease_until = 0.
        self._zero_count = 0
        self._stop_confirmed = False
        self._error = ""
        self._stopped.clear()

    def _check_run_settings(self, args, *, start=False):
        new_session = start and not self._running
        dry_run = self._effective_dry_run
        # Allow a safer session choice only before taking ownership. A repeat
        # or resume must match the current mode and cannot silently switch it.
        if new_session and args.get("dry_run") is True:
            dry_run = True
        for key, value in (("dry_run", dry_run), ("rotate_only", self._rotate_only)):
            if key in args and type(args[key]) is not bool:
                raise ValueError(f"{key} must be a boolean")
            if key in args and args[key] is not value:
                raise ValueError(f"{key} conflicts with the current setting. Pause or stop before config.")
        # A plain start can only open a dry session or read the existing
        # one. Explicit live starts and live resumes need fresh confirmation.
        if start and "confirm" not in args and "dry_run" not in args:
            if new_session:
                return True
            if not dry_run:
                self._check_live_replay(args)
        elif not dry_run:
            _require_live_confirmation(args)
        return dry_run

    def _check_session(self, args):
        # Only a new session defaults to INPUT_TOPIC. An omitted topic keeps
        # the current wire. Explicit empty or conflicting inputs still fail.
        if ("input_topic" in args or "input_topics" in args) and _input_topic(args) != self._input:
            raise RuntimeError("stop before changing the input topic")
        instance = _instance_id(args)
        if instance is not None and self._instance_id is not None and instance != self._instance_id:
            raise RuntimeError("stop before changing the base_servo instance")

    def _check_live_replay(self, args):
        # Core replays start when starting a project. This path can only
        # read an existing session, never reserve the chassis, arm or resume.
        if self._instance_id is not None and "instance_id" not in args:
            raise RuntimeError("repeat the live start with the same base_servo instance")
        # Panther currently has no force/torque abort source. A latched
        # sink must still never be presented as a healthy live session.
        if (self._error or not self._reserved or self._sink is None or self._sink.stats()["aborted"]
                or self._process is None or not self._process.is_alive()
                or self._thread is None or not self._thread.is_alive()):
            raise RuntimeError(self._error or "base_servo session is not healthy; check info")

    def _start(self, args):
        with self._lock:
            if self._running:
                self._check_session(args)
                if self._paused:
                    raise RuntimeError("base_servo is paused; use resume")
                self._check_run_settings(args, start=True)
                return self.info()
            if self._reserved:
                raise RuntimeError("previous stop is unconfirmed")
            topic = _input_topic(args)
            instance = _instance_id(args)
            dry_run = self._check_run_settings(args, start=True)
            # A retry can confirm the third zero inside _step before the old
            # output thread reaches its exit check. Never rearm it by starting
            # a new session during that window.
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous output thread is still stopping. Retry start after it exits.")
            self.device.base_check_available("base_servo")
            self.device.servo_prepare(dry_run)
            self._session_dry_run = dry_run and not self._dry_run
            if self._session_dry_run:
                print(f"[base_servo] {DRY_SESSION_WARNING}", flush=True)
            self._arm()
            self._running = True
            self._input = topic
            self._instance_id = instance
            self._inbox = self._ctx.Queue(maxsize=1)
            self._closing = self._ctx.Event()
            ready = self._ctx.Event()
            self._process = self._ctx.Process(target=_receive,
                args=(topic, int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42")),
                      "/opt/phanthy-motus/dds-local.xml", self._inbox, ready, self._closing), daemon=True)
            self._thread_end.clear()
            self._thread = threading.Thread(target=self._loop, daemon=True, name="panther_base_servo")
            try:
                self._process.start()
                self._thread.start()
            except Exception:
                self._running = False
                self._paused = True
                self._reserved = False  # No output has been applied during setup.
                self._closing.set()
                self._stopped.set()
                if self._process.pid is not None and self._process.is_alive():
                    self._process.terminate()
                    self._process.join(timeout=2)
                raise
        if not ready.wait(8) or not self._process.is_alive():
            self._halt(stop=True)
            raise RuntimeError("control input receiver did not start")
        # The output thread can have lost its reader during receiver setup.
        # Never mask that pause as a successful start or release its stop gate.
        with self._lock:
            if self._paused:
                raise RuntimeError(self._error or "base_servo paused during start")
            return self.info()

    def _halt(self, stop=False):
        with self._lock:
            new_hold = self._running and not self._paused
            self._paused = True
            self._pending = None
            self._hold(count=new_hold)
            if stop:
                self._running = False
                if self._closing is not None:
                    self._closing.set()
            process = self._process if stop else None
        # The independent output thread must keep running while we await zeros.
        self._stopped.wait(1.)
        if process is not None:
            process.join(timeout=2)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
            if self._thread is not None and self._stopped.is_set():
                self._thread.join(timeout=2)
            with self._lock:
                self._process = None
                if self._inbox is not None:
                    self._inbox.close()
                    self._inbox = None
        with self._lock:
            return self.info()

    def pause_for_explicit_command(self):
        if self._reserved:
            self._paused = True
            self._hold()
            # Called under the shared chassis gate. Emit a bounded zero burst
            # synchronously; the normal output thread cannot take this lock.
            for _ in range(3):
                self._zero()
                if self._stop_confirmed:
                    break
                time.sleep(.05)
            if not self._stop_confirmed:
                raise RuntimeError("base_servo stop is unconfirmed; explicit motion refused")

    def _publish(self, values):
        try:
            matched = self._effective_dry_run or self.device.servo_publish(values)
        except Exception as exc:
            raise _OutputFailed(str(exc)) from exc
        finally:
            # A failed attempt also consumes its periodic output slot. Explicit
            # stop requests still have their independent priority zero path.
            self._last_publish = time.monotonic()
        if not matched:
            kind = "nonzero" if any(values) else "zero"
            raise _OutputFailed(f"{kind} output has no matched subscriber")
        self._last_output_nonzero = any(values)

    def _apply(self, values, _gripper=None):
        values = tuple(values)
        if self._rotate_only:
            values = (0., 0., 0., 0., 0., values[5])
        self._publish(values)
        self._values = values
        self._last_apply = self._last_publish
        self._zero_count = 0 if any(values) else self._zero_count + 1
        self._stop_confirmed = self._zero_count >= 3
        self._applied += 1
        if any(values) and self._resume_reason:
            reason, self._resume_reason = self._resume_reason, None
            if self._last_apply - self._last_resume_log >= RESUME_LOG_INTERVAL_S:
                self._last_resume_log = self._last_apply
                print(f"[base_servo] nonzero control resumed after {reason} (dry_run={self._effective_dry_run})",
                      flush=True)

    def _hold(self, resume_reason=None, *, count=True):
        if resume_reason:
            self._resume_reason = resume_reason
        self._values = ZERO
        self._lease_until = 0.
        if count:
            self._holds += 1
        if self._sink is not None:
            self._sink.rebase(ZERO)

    def _stop_failed(self, reason):
        # Count the transition, not every failed zero write while paused.
        # Always reset the lease, zero streak and sink on each failed retry.
        new_hold = not self._paused
        self._paused = True
        self._pending = None
        self._zero_count = 0
        self._stop_confirmed = False
        # Preserve the triggering write error across subsequent stop retries.
        self._error = self._error or reason or "base_servo output failed"
        self._last_fault = self._error
        self._hold(count=new_hold)

    def _zero(self):
        try:
            self._publish(ZERO)
        except _OutputFailed as exc:
            self._stop_failed(str(exc))
            return
        self._zero_count += 1
        if self._zero_count >= 3:
            self._stop_confirmed = True
            if self._paused or not self._running:
                self._reserved = False
                self._stopped.set()

    def _check_velocity_target(self, fields, prefix):
        for key, target in (("format", "control/velocity"), ("resource", "base"),
                            ("frame", self._descriptor.frame), ("frame_id", self._descriptor.frame)):
            if key in fields and fields[key] != target:
                raise ValueError(f"{prefix}{key} must match Panther {target}")

    def _check_velocity_stream(self, command):
        # Legacy head twists may lack a resource, including between echoes.
        # The legacy source is only a veto, never a grant to any other sender.
        # Retire with the /head_cmd veto in _input_topic under the same conditions.
        if command.get("source") == "mcp__actucore__navi_head":
            raise ValueError("Navi head_cmd cannot drive the Panther chassis")
        echo = command.get("control_interface", {})
        if not isinstance(echo, dict):
            raise ValueError("control_interface must be an object")
        for key in ("control_interface", "mode", "dof", "joint_names"):
            if key in echo and echo[key] != self._raw[key]:
                raise ValueError(f"control_interface.{key} conflicts with Panther twist")
        # Ordinary Core commands have no top-level frame or units. An optional
        # extension must agree with every other explicit declaration.
        for prefix, fields in (("control_interface.", echo), ("", command)):
            self._check_velocity_target(fields, prefix)
            groups = fields.get("groups", [])
            if not isinstance(groups, list):
                raise ValueError(f"{prefix}groups must be an array")
            for i, group in enumerate(groups):
                if not isinstance(group, dict):
                    raise ValueError(f"{prefix}groups[{i}] must be an object")
                self._check_velocity_target(group, f"{prefix}groups[{i}].")
            units = fields.get("units", {})
            if not isinstance(units, dict):
                raise ValueError(f"{prefix}units must be an object")
            for key, expected in self._raw["units"].items():
                if key in units and units[key] != expected:
                    raise ValueError(f"{prefix}units.{key} must be {expected}")

    def _accept(self, command, received):
        try:
            # The receiver's arrival time is local to this adapter. The sink
            # owns all checks on the timestamps inside the command.
            if received < self._arm_time:
                raise ValueError("command arrived before the current start/resume")
            if isinstance(command, dict):
                self._check_velocity_stream(command)
        except (ValueError, TypeError) as exc:
            self._rejected += 1
            self._adapter_rejected += 1
            self._last_command = {"verdict": Verdict.REJECTED.value, "reason": str(exc)}
            return
        try:
            outcome = self._sink.submit(command)
        except _OutputFailed as exc:
            self._stop_failed(str(exc))
            self._last_command = {"verdict": Verdict.ABORTED.value, "reason": str(exc)}
            return
        except (ValueError, TypeError) as exc:
            self._rejected += 1
            self._sink_submit_errors += 1
            self._last_command = {"verdict": Verdict.REJECTED.value, "reason": str(exc)}
            return
        self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
        if outcome.applied:
            self._lease_until = outcome.expires_at_ms / 1000
        else:
            self._rejected += 1

    def _step(self):
        with self._lock:
            now = time.monotonic()
            if self._running and not self._paused:
                if self._process is not None and not self._process.is_alive():
                    self._error = "control input receiver exited"
                    self._last_fault = self._error
                    self._paused = True
                    self._hold()
                else:
                    if any(self._values) and now >= self._lease_until:
                        self._hold("command expiry")
                        self._zero()
                        if self._paused:
                            return
                    if self._inbox is not None:
                        try:
                            self._pending = self._inbox.get_nowait()
                        except queue.Empty:
                            pass
                    if self._pending is not None:
                        cmd, received = self._pending
                        explicit_zero = isinstance(cmd, dict) and cmd.get("values") == list(ZERO)
                        if explicit_zero or now - self._last_apply >= 1 / MAX_HZ:
                            self._pending = None
                            self._accept(cmd, received)
                    self._sink.tick()
            now = time.monotonic()
            if self._reserved and now - self._last_publish >= 1 / MAX_HZ:
                if self._running and not self._paused and self._lease_until > now and any(self._values):
                    try:
                        self._publish(self._values)
                    except _OutputFailed as exc:
                        self._stop_failed(str(exc))
                else:
                    if any(self._values):
                        self._hold("command expiry")
                    self._zero()

    def _loop(self):
        while not self._thread_end.wait(.01):
            try:
                self._step()
            except Exception as exc:
                with self._lock:
                    self._stop_failed(str(exc))
            with self._lock:
                if not self._running and not self._reserved:
                    return

    def info(self):
        with self._lock:
            if self._reserved and self._paused and not self._stop_confirmed:
                state = "stop_unconfirmed"
            elif not self._running:
                state = "idle"
            elif self._paused:
                state = "paused"
            # Wall time can cross the lease deadline between output ticks.
            # Only a real (or dry-run) write can report the return to zero.
            elif self._last_output_nonzero:
                state = "running"
            else:
                state = "ready"
            sink = self._sink.stats() if self._sink else None
            dry_run = self._effective_dry_run
            warning = ""
            if dry_run:
                warning = ("当前为空跑，running 仅表示正在模拟，不发送底盘速度指令。"
                           if self._dry_run else DRY_SESSION_WARNING)
            return {"state": state, "input_topic": self._input, "dry_run": dry_run,
                    "configured_dry_run": self._dry_run, "dry_run_only": self._dry_run_only,
                    "session_dry_run_override": dry_run and not self._dry_run,
                    "warning": warning,
                    "rotate_only": self._rotate_only, "reserved": self._reserved,
                    "stop_confirmed": self._stop_confirmed, "error": self._error,
                    "fault": state in ("paused", "stop_unconfirmed") and bool(self._error),
                    "last_fault": self._last_fault,
                    "applied": self._applied, "holds": self._holds, "rejected": self._rejected,
                    "last_command": self._last_command, "adapter_rejected": self._adapter_rejected,
                    "sink_submit_errors": self._sink_submit_errors, "sink": sink,
                    "control_interface": copy.deepcopy(self._raw)}
