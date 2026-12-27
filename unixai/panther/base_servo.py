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


class _OutputFailed(RuntimeError):
    """An output failure requires a stop, even if the writer raised ValueError."""


def _require_live_confirmation(args):
    if args.get("confirm") is not True:
        raise ValueError("Robot output requires operator confirmation for this call (confirm=true).")


def _wiring_without_motion_settings(args):
    # _input_topic has already checked cardinality and agreement. Extra Core
    # metadata does not grant permission to move or identify the caller.
    return (args.get("_tool_name") == "base_servo"
            and isinstance(args.get("instance_id"), str) and bool(args["instance_id"].strip())
            and ("input_topic" in args or "input_topics" in args)
            and not {"dry_run", "rotate_only", "confirm"}.intersection(args))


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
        self._dry_run = config.get("dry_run", False)
        self._rotate_only = config.get("rotate_only", False)
        if type(self._dry_run) is not bool or type(self._rotate_only) is not bool:
            raise ValueError("base_servo toggles must be booleans")
        self._dry_run_only = dry_run_only
        if self._dry_run_only:
            self._dry_run = True
        self._warning = ""
        self._ctx = mp.get_context("spawn")
        self._process = self._inbox = self._closing = None
        self._thread = None
        self._thread_end = threading.Event()
        self._stopped = threading.Event()
        self._stopped.set()
        self._running = self._paused = self._reserved = False
        self._sink = None
        self._input = ""
        self._values = ZERO
        self._lease_until = 0.
        self._arm_time = 0.
        self._last_publish = self._last_apply = 0.
        self._last_output_nonzero = False
        self._pending = None
        self._zero_count = 0
        self._stop_confirmed = True
        self._error = ""
        self._last_command = None
        self._resume_reason = None
        self._last_resume_log = float("-inf")
        self._applied = self._holds = self._rejected = 0
        self._adapter_rejected = 0

    def get_tool(self):
        toggles = {key: {"type": "boolean", "default": getattr(self, "_" + key)}
                   for key in ("dry_run", "rotate_only")}
        if self._dry_run_only:
            toggles["dry_run"].update(
                const=True, description="Dry run only. Robot output requires explicit deployment enablement and restart.")
        return {"name": self.name, "type": "actuator", "multiInstance": False,
                "description": "Panther base servo for one Navi control/velocity input. Robot output requires operator confirmation.",
                "inputSchema": {"type": "object", "required": ["action"], "additionalProperties": False,
                    "properties": {"action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info", "config"]},
                                   "instance_id": {"type": "string"},
                                   "input_topic": {"type": "string", "default": INPUT_TOPIC},
                                   "input_topics": {"type": "array", "minItems": 1, "maxItems": 1,
                                                    "items": {"type": "string"}},
                                   "confirm": {"type": "boolean",
                                               "description": "Operator approval for this call only. Required to turn off dry run and for each live start or resume."},
                                   **{key: {"type": "boolean"} for key in toggles}},
                    # Core replays configSchema fields and exposes x-action-params
                    # to the model. Keep confirmation out of both channels.
                    "x-action-params": {"start": {"params": ["input_topic"]},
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
            if action in ("start", "config") and self._dry_run_only and args.get("dry_run") is False:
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
                    self._check_run_settings(args, dry_run=self._dry_run)
                    self.device.base_check_available("base_servo")
                    self.device.servo_prepare(self._dry_run)
                    if self._process is None or not self._process.is_alive():
                        raise RuntimeError("control input receiver exited; stop and start again")
                    self._arm(resume_reason="explicit resume")
                elif action == "config":
                    if self._reserved:
                        raise RuntimeError("pause/stop and confirm zero output before configuration")
                    updates = {key: args[key] for key in ("dry_run", "rotate_only") if key in args}
                    if any(type(v) is not bool for v in updates.values()):
                        raise ValueError("dry_run and rotate_only must be booleans")
                    if self._dry_run and updates.get("dry_run") is False:
                        _require_live_confirmation(args)
                    for key, value in updates.items():
                        setattr(self, "_" + key, value)
                    if "dry_run" in updates:
                        self._warning = ""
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
            self._adapter_rejected = 0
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

    def _check_run_settings(self, args, *, dry_run):
        for key in ("dry_run", "rotate_only"):
            if key in args and args[key] is not getattr(self, "_" + key):
                raise ValueError(f"{key} conflicts with the current setting. Pause or stop before config.")
        if not dry_run:
            _require_live_confirmation(args)

    def _start(self, args):
        topic = _input_topic(args)
        with self._lock:
            if self._running:
                if topic != self._input:
                    raise RuntimeError("stop before changing the input topic")
                if self._paused:
                    raise RuntimeError("base_servo is paused; use resume")
            elif self._reserved:
                raise RuntimeError("previous stop is unconfirmed")
            dry_run = self._dry_run or (not self._running and _wiring_without_motion_settings(args))
            self._check_run_settings(args, dry_run=dry_run)
            if self._running:
                return self.info()
            # A retry can confirm the third zero inside _step before the old
            # output thread reaches its exit check. Never rearm it by starting
            # a new session during that window.
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous output thread is still stopping. Retry start after it exits.")
            self.device.base_check_available("base_servo")
            self.device.servo_prepare(dry_run)
            if dry_run and not self._dry_run:
                # Persist the safe mode through pause, replay and restart.
                # Only a new, confirmed config may change it back.
                self._dry_run = True
                self._warning = ("No operator confirmation on project start. Dry run only for now. "
                                 "Robot output requires confirm=true on config and again on start or resume.")
                print(f"[base_servo] {self._warning}", flush=True)
            self._arm()
            self._running = True
            self._input = topic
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
            self._paused = True
            self._pending = None
            self._hold()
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
            matched = self._dry_run or self.device.servo_publish(values)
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
                print(f"[base_servo] nonzero control resumed after {reason} (dry_run={self._dry_run})",
                      flush=True)

    def _hold(self, resume_reason=None):
        if resume_reason:
            self._resume_reason = resume_reason
        self._values = ZERO
        self._lease_until = 0.
        self._holds += 1
        if self._sink is not None:
            self._sink.rebase(ZERO)

    def _stop_failed(self, reason):
        self._paused = True
        self._pending = None
        self._zero_count = 0
        self._stop_confirmed = False
        # Preserve the triggering write error across subsequent stop retries.
        self._error = self._error or reason
        self._hold()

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

    def _check_velocity_stream(self, command):
        # NaviPlugin._step_head in actucore/plugins/navi/plugin.py sets this
        # source. On a custom topic a pure yaw otherwise looks like a chassis
        # turn, even with Navi's standard descriptor echo.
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
            units = fields.get("units", {})
            if not isinstance(units, dict):
                raise ValueError(f"{prefix}units must be an object")
            for key, expected in self._raw["units"].items():
                if key in units and units[key] != expected:
                    raise ValueError(f"{prefix}units.{key} must be {expected}")
            for key in ("frame", "frame_id"):
                if key not in fields or fields[key] == self._descriptor.frame:
                    continue
                raise ValueError(f"{prefix}{key} must match Panther base_link")

    def _accept(self, command, received):
        try:
            # The receiver's arrival time is local to this adapter. The sink
            # owns all checks on the timestamps inside the command.
            if received < self._arm_time:
                raise ValueError("command arrived before the current start/resume")
            if isinstance(command, dict):
                self._check_velocity_stream(command)
            outcome = self._sink.submit(command)
            self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
            if outcome.applied:
                self._lease_until = outcome.expires_at_ms / 1000
            else:
                self._rejected += 1
        except _OutputFailed as exc:
            self._stop_failed(str(exc))
            self._last_command = {"verdict": Verdict.ABORTED.value, "reason": str(exc)}
        except (ValueError, TypeError) as exc:
            self._rejected += 1
            self._adapter_rejected += 1
            self._last_command = {"verdict": Verdict.REJECTED.value, "reason": str(exc)}

    def _step(self):
        with self._lock:
            now = time.monotonic()
            if self._running and not self._paused:
                if self._process is not None and not self._process.is_alive():
                    self._error = "control input receiver exited"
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
            if sink is not None:
                # Include pre-submit rejections in this session's reported
                # total without mutating the shared sink's own counters.
                sink["adapter_rejected"] = self._adapter_rejected
                if self._adapter_rejected:
                    counters = sink["counters"]
                    counters["rejected"] = counters.get("rejected", 0) + self._adapter_rejected
            return {"state": state, "input_topic": self._input, "dry_run": self._dry_run,
                    "dry_run_only": self._dry_run_only, "warning": self._warning,
                    "rotate_only": self._rotate_only, "reserved": self._reserved,
                    "stop_confirmed": self._stop_confirmed, "error": self._error,
                    "applied": self._applied, "holds": self._holds, "rejected": self._rejected,
                    "last_command": self._last_command, "sink": sink,
                    "control_interface": copy.deepcopy(self._raw)}
