"""motus.control/1 twist consumer for ActuCore navi (SI units)."""

import json
import math
import time

from can_runtime import SERVO_GUARD_REASONS, TX_FAULT, servo_tx_fault
from common.control import ControlSink, Verdict, parse_descriptor
from common.vendor_runtime import tool

WATCHDOG_MS = 300
DEFAULT_SOURCES = ["mcp__actucore__navi"]


def _control_topic(args):
    # Agent Core also sends the first item as input_topic for multiple wires.
    topic = args.get("input_topic")
    if "input_topics" in args:
        topics = args["input_topics"]
        if (not isinstance(topics, list) or len(topics) != 1 or
                ("input_topic" in args and topic != topics[0])):
            raise ValueError("connect exactly one control/velocity input")
        topic = topics[0]
    if not isinstance(topic, str) or not topic.strip() or topic != topic.strip():
        raise ValueError("input_topic is required")
    if "head_cmd" in topic.lower().split("/"):
        raise ValueError("connect a chassis velocity topic, not head_cmd")
    return topic


def build_descriptor(config):
    linear = float(config.get("max_linear_m_s", 1.0))
    angular = math.radians(float(config.get("max_angular_deg_s", 60)))
    if not math.isfinite(linear) or not 0 < linear <= 1.3:
        raise ValueError("servo linear limit must be in (0, 1.3] m/s")
    if not math.isfinite(angular) or not 0 < angular <= 2:
        raise ValueError("servo angular limit must be in (0, 2] rad/s")
    descriptor = {
        "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {"lower": [-linear, 0, 0, 0, 0, -angular],
                   "upper": [linear, 0, 0, 0, 0, angular],
                   "max_delta_per_step": [0.1, 1e-6, 1e-6, 1e-6, 1e-6, 0.2],
                   "zero_immediate": True},
        "frame": "base_link",
        "groups": [{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
        "rate": {"max_hz": 50, "expected_hz": 10,
                 "watchdog_ms": WATCHDOG_MS, "max_command_ttl_ms": WATCHDOG_MS,
                 "max_obs_age_ms": 500},
        "force_torque": None,
    }
    parse_descriptor(descriptor)
    return descriptor


class BunkerServo:
    """All methods and callbacks serialize with the device's motion lock."""

    def __init__(self, device):
        self.device = device
        self.enabled = device.config.get("bunker_servo_enabled", True)
        if type(self.enabled) is not bool:
            raise ValueError("bunker_servo_enabled must be a YAML boolean")
        self.descriptor = build_descriptor(device.config)
        sources = device.config.get("bunker_servo_sources", DEFAULT_SOURCES)
        if (not isinstance(sources, list) or not sources or any(
                not isinstance(s, str) or not s or s != s.strip()
                or s.lower().endswith("_head") for s in sources)):
            raise ValueError("bunker_servo_sources must list chassis velocity sources")
        self.sources = tuple(sources)
        self.running = False
        self.paused = False
        self.topic = ""
        self.subscription = None
        self.sink = None
        self.last_error = ""
        self.last_drop = ""
        self._generation = 0
        self.stop_failed = False
        self.last_fault = None
        self.last_activity = None

    def get_tool(self):
        return tool("bunker_servo", "actuator", "Bunker Mini 底盘伺服，接收 Navi 的单路前进与偏航速度",
            {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info"]},
                "input_topic": {"type": "string"}}, "required": ["action"],
             "x-action-params": {"pause": {"params": [], "description": "停车并暂停导航输入"},
                                 "resume": {"params": [], "description": "复查底盘后接收新速度帧"}},
             "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                         "on_interrupt_all": {"action": "pause"}},
             "x-is-dangerous": True, "x-resource": ["base"]},
            topic_in=[{"format": "control/velocity", "desc": "motus.control/1 twist，vx 为 m/s，wz 为 rad/s"}])

    def _new_sink(self):
        # Integer millisecond timestamps cannot distinguish a queued command
        # from a new command in the tick that opened the session.
        sink = ControlSink(self.descriptor, self._apply, reject_raw_bounds=True,
                           hold_on_command_expiry=True, require_live_lease=True, require_observation=True,
                           min_stamp_ms=int(time.time() * 1000) + 1, future_tolerance_ms=0,
                           on_watchdog=self._hold, on_abort=self._hold)
        sink.rebase([0.0] * 6)
        return sink

    def _compatible(self, command):
        if (not isinstance(command, dict) or "gripper" in command
                or command.get("source") not in self.sources):
            return False
        for metadata in (command, command.get("control_interface", {})):
            if (not isinstance(metadata, dict)
                    or metadata.get("frame_id", "base_link") != self.descriptor["frame"]):
                return False
            # A legacy Navi primary port can also target a head. The source
            # and a pure yaw vector alone cannot distinguish that stream.
            if (metadata.get("format", "control/velocity") != "control/velocity"
                    or metadata.get("resource", "base") != "base"):
                return False
            groups = metadata.get("groups", [])
            if not isinstance(groups, list) or any(
                    not isinstance(g, dict) or g.get("resource", "base") != "base"
                    or g.get("format", "control/velocity") != "control/velocity" for g in groups):
                return False
            # ControlSink validates and counts top-level mode/dof errors.
            # It does not inspect an optional descriptor echo.
            keys = ("frame", "joint_names", "units")
            if metadata is not command:
                keys += ("mode", "dof")
            for key in keys:
                if key in metadata and metadata[key] != self.descriptor[key]:
                    return False
        return True

    def _hold(self):
        self.stop_locked()
        self.sink.rebase([0.0] * 6)

    def stop_locked(self):
        """Stop under _motion_lock, including a handoff to a reserved move."""
        failure = "StopFailed"
        try:
            result = self.device.can.stop_motion()
            if result.get("zero_skipped"):
                failure = "StopSkipped: " + result["zero_skipped"]
                raise RuntimeError(failure)
            if (result.get("zero_command_required") and not result.get("zero_command_sent")
                    or self.device.can.target_status()["last_tx_error"]):
                raise RuntimeError("CAN zero velocity transmission failed")
            return result
        except Exception:
            self.paused = self.running
            self.stop_failed = True
            self.last_error = failure
            raise

    def _check_tx(self):
        status = self.device.can.target_status()
        if servo_tx_fault(status["last_tx_error"], status["cancel_reason"]):
            raise RuntimeError(TX_FAULT)

    def _fault(self, exc):
        if self.stop_failed:
            return
        self.last_error = type(exc).__name__
        # Keep the cause separate from the subsequent zero-send outcome.
        # Never echo a malformed payload or arbitrary exception details.
        reason = str(exc) if isinstance(exc, RuntimeError) else ""
        self.last_fault = {"type": self.last_error,
                           "reason": reason if reason in SERVO_GUARD_REASONS else None}
        self.paused = True
        try:
            self.stop_locked()
        except Exception:
            # stop_locked latches the failure. Keep the telemetry thread alive.
            pass

    def _apply(self, values, _gripper):
        # set_target revalidates fresh chassis state and critical fault flags.
        command = self._command
        deadline = min(command["stamp_ms"] + min(command["ttl_ms"], WATCHDOG_MS),
                       command["obs_stamp_ms"] + self.sink.descriptor.max_obs_age_ms)
        self.device.can.set_target(values[0], values[5], lease_s=WATCHDOG_MS / 1000,
                                   servo_deadline_ms=deadline)

    def on_command(self, message, generation=None):
        sink = self.sink
        with self.device._motion_lock:
            if (not self.running or self.paused or self.device._active_move_id is not None
                    or sink is not self.sink
                    or (generation is not None and generation != self._generation)):
                return
            try:
                self._check_tx()
                sink.tick()
                command = json.loads(message.data)
                if not self._compatible(command):
                    if self.last_error != "IncompatibleNaviFrame":
                        print("[bunker_servo] IncompatibleNaviFrame: check source and velocity metadata", flush=True)
                    self.last_error = "IncompatibleNaviFrame"
                    return
                was_holding = sink.holding
                self._command = command
                outcome = sink.submit(command)
                if not outcome.applied:
                    # Contract errors can quote an arbitrary value from the wire.
                    reason = (outcome.reason if len(outcome.reason) <= 160
                              else "Navi frame refused: diagnostic exceeded 160 characters")
                    if outcome.verdict == Verdict.DROPPED:
                        self.last_drop = reason
                    else:
                        self.last_error = reason
                else:
                    self.last_error = ""
                if outcome.applied and was_holding:
                    self.last_activity = {"event": "resumed", "stamp_ms": int(time.time() * 1000)}
                    print("[bunker_servo] resumed after hold on a fresh velocity command", flush=True)
            except Exception as exc:
                self._fault(exc)

    def tick(self):
        with self.device._motion_lock:
            if self.running and not self.paused and self.device._active_move_id is None:
                try:
                    self._check_tx()
                    self.sink.tick()
                except Exception as exc:
                    self._fault(exc)

    def pause_locked(self):
        if self.running:
            self.paused = True
            if self.device._active_move_id is None:
                return self.stop_locked()
        return None

    def dispatch(self, action, args):
        with self.device._motion_lock:
            if not self.enabled and action != "stop":
                raise RuntimeError("bunker_servo is disabled")
            if action == "info":
                return {"state": "paused" if self.paused else "running" if self.running else "idle",
                        "input_topic": self.topic, "control_interface": self.descriptor,
                        "accepted_sources": list(self.sources),
                        "topic_in": ([{"format": "control/velocity", "topic": self.topic}]
                                     if self.running and self.topic else []),
                        "last_error": self.last_error, "last_drop": self.last_drop,
                        "stop_failed": self.stop_failed,
                        "last_fault": self.last_fault,
                        "last_activity": self.last_activity,
                        "sink": self.sink.stats() if self.sink else {}}
            if action in ("stop", "pause"):
                try:
                    receipt = self.pause_locked() or {}
                finally:
                    if action == "stop":
                        if self.subscription is not None:
                            self.device.bridge.unbind_control(self.subscription)
                        self.subscription = None
                        self.running = self.paused = False
                        self.sink = None
                        self.topic = ""
                # An idle subscription never certifies a failed chassis stop.
                if self.stop_failed:
                    receipt = {**receipt, "stop_failed": True, "last_error": self.last_error}
                return {**receipt, "state": "paused" if self.running else "idle"}
            if action not in ("start", "resume"):
                raise ValueError("unknown bunker_servo action")
            if not self.device._motion_enabled:
                raise RuntimeError("movement is disabled by BUNKER_MOTION_ENABLED=0")
            if self.device._active_move_id is not None:
                raise RuntimeError("base_drive.move is running")
            if self.stop_failed or self.device._relative_faulted:
                raise RuntimeError("base stop unconfirmed; inspect the chassis first")
            if action == "resume" and not self.running:
                raise ValueError("start bunker_servo with an input_topic first")
            if action == "resume" and not self.paused:
                raise RuntimeError("bunker_servo is already running")
            if action == "start":
                topic = _control_topic(args)
                if self.running:
                    raise RuntimeError("bunker_servo is already started")
                self._generation += 1
            # Validate/bind the ROS topic before any chassis side effect. A
            # callback cannot apply a target until this locked start completes.
            generation = self._generation
            subscription = (self.device.bridge.bind_control(
                topic, lambda message: self.on_command(message, generation))
                if action == "start" else None)
            try:
                self.device.can.request_control_mode(None)
                self.device.can.validate_target(0.0, 0.0)
                self.stop_locked()
                if action == "start":
                    sink = self._new_sink()
                    self.last_activity = None
                else:
                    # A pause keeps the subscription and the Navi sequence.
                    # Only a new subscription can start a new source session.
                    sink = self.sink
                    sink.rearm(min_stamp_ms=int(time.time() * 1000) + 1)
                    sink.rebase([0.0] * 6)
            except Exception:
                if subscription is not None:
                    self.device.bridge.unbind_control(subscription)
                raise
            if action == "start":
                self.subscription = subscription
                self.topic = topic
            self.sink = sink
            self.running = True
            self.paused = False
            self.last_error = ""
            self.last_drop = ""
            self.last_fault = None
            return {"state": "running", "input_topic": self.topic,
                    "control_interface": self.descriptor}
