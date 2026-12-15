#!/usr/bin/env python3
"""Continuous joint control for Franka FR3 — motus.control/1 servo card.

`joint_control` in device.py is the call-shaped path: one absolute target per
`tools/call`, an ACP completion, and a bounded move per request. That fits an
LLM issuing high-level poses, and does not fit an execution model (VLA / grasp
policy) emitting tens of commands per second.

This card is the stream-shaped path (`motus.control/1`). It subscribes to a
`control/joint` DDS topic, validates every incoming command through
`common.control.ControlSink` (freshness, arbitration, step clamping, hard
limits, watchdog, and escalation), and forwards surviving targets to the FR3
control session.

WIP Draft skeleton:
- Descriptor, ControlSink safety chain, ROS 2 subscription, pause/resume/stop
  lifecycle, and unit tests are implemented here.
- Native 1 kHz streaming servo (`read_state.cpp`) and `force_torque` telemetry
  (`O_F_ext_hat_K` / `tau_ext_hat_filtered`) will be wired in subsequent
  commits on this branch before marking Ready for Review.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor
from common.vendor_runtime import action_schema, tool

try:
    from hardware import JOINT_LOWER, JOINT_MARGIN, JOINT_UPPER, canonical_ip
except ImportError:
    from franka.fr3.hardware import JOINT_LOWER, JOINT_MARGIN, JOINT_UPPER, canonical_ip

log = logging.getLogger(__name__)

JOINT_NAMES = tuple(f"fr3_joint{i}" for i in range(1, 8))
# Conservative initial streaming limits matching joint_control's safe envelope;
# native 1 kHz streaming will refine per-joint velocity caps.
DEFAULT_EXPECTED_HZ = 30.0
MAX_HZ = 100.0
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300
MAX_JOINT_VELOCITY_RAD_S = math.radians(10.0)


def build_descriptor(expected_hz: float = DEFAULT_EXPECTED_HZ) -> dict:
    """Build the FR3 motus.control/1 descriptor from the same limits as joint_control."""
    lower = [lo + JOINT_MARGIN for lo in JOINT_LOWER]
    upper = [hi - JOINT_MARGIN for hi in JOINT_UPPER]
    max_velocity = [MAX_JOINT_VELOCITY_RAD_S] * len(JOINT_NAMES)
    period = 1.0 / expected_hz
    max_delta = [speed * period for speed in max_velocity]
    return {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": len(JOINT_NAMES),
        "joint_names": list(JOINT_NAMES),
        "units": {"angle": "rad", "time": "s"},
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_velocity,
            "max_delta_per_step": max_delta,
        },
        "frame": "fr3_link0",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        # Explicitly null until native O_F_ext_hat_K / tau_ext_hat_filtered
        # protection is wired into the 1 kHz control loop.
        "force_torque": None,
        "urdf_ref": "model",
    }


class FrankaServoPlugin:
    """Stream-shaped FR3 joint servo card consuming motus.control/1 commands."""

    PREFIX = "servo"

    def __init__(
        self,
        config,
        namespace="franka",
        ros2=None,
        *,
        manager=None,
        controller_configuration=None,
        apply_fn=None,
        stop_fn=None,
        on_transition=None,
        clock=None,
        wall_clock=None,
    ):
        self._config = dict(config or {})
        self._namespace = (namespace or "franka").strip("/") or "franka"
        self._ros2 = ros2
        self._manager = manager
        self._controller_configuration = controller_configuration
        self._apply_fn = apply_fn
        self._stop_fn = stop_fn
        self._on_transition = on_transition
        self._clock = clock
        self._wall_clock = wall_clock
        servo_cfg = self._config.get("servo", {}) or {}
        self._expected_hz = float(servo_cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(self._expected_hz) or not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"servo.expected_hz must be in (0, {MAX_HZ}]")
        self._descriptor_raw = build_descriptor(self._expected_hz)
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = threading.RLock()
        self._card_config: dict = {}
        self._sink: ControlSink | None = None
        self._node = None
        self._spin_stop = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._watchdog_thread: threading.Thread | None = None
        self._input_topic = ""
        self._robot_ip = ""
        self._session = None
        self._servo_command_id: str | None = None
        self._owner = f"servo-{id(self)}"
        self._running = False
        self._paused = False
        self._hold_reason: str | None = None
        self._last_transition: dict | None = None
        self._transitions: list[dict] = []
        self._last_outcome: dict | None = None
        self._rejects: list[str] = []

    def get_tools(self):
        schema = action_schema(
            {
                "pause": (
                    [],
                    "Stop driving the FR3 arm and hold the current pose while staying subscribed; resume continues.",
                ),
                "resume": ([], "Continue applying incoming motus.control/1 commands."),
            },
            {
                "input_topic": {
                    "type": "string",
                    "description": "control/joint DDS topic to consume.",
                },
                "robot_ip": {
                    "type": "string",
                    "description": "FR3 controller IP (standalone mode without controller_configuration).",
                },
                "arm": {
                    "type": "string",
                    "enum": ["left", "right"],
                    "description": "Arm selector when controller_configuration is active.",
                },
                "confirm_motion": {
                    "type": "boolean",
                    "const": True,
                    "description": "Explicit operator confirmation required to arm continuous FR3 motion.",
                },
            },
        )
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "pause"},
            "on_interrupt_all": {"action": "pause"},
        }
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "arm"
        definition = tool(
            self.PREFIX,
            "actuator",
            f"Continuous Franka FR3 joint control from a motus.control/1 stream (up to {self._expected_hz:g} Hz)",
            schema,
            topic_in=[
                {
                    "format": "control/joint",
                    "desc": "motus.control/1 joint_position commands",
                }
            ],
        )
        cfg_props = {
            "confirm_motion": {
                "type": "boolean",
                "title": "Confirm continuous motion",
                "default": False,
                "scope": "instance",
                "description": "Explicit operator confirmation required to arm continuous FR3 servo motion.",
            },
        }
        if self._controller_configuration is not None:
            cfg_props["arm"] = {
                "type": "string",
                "title": "Arm",
                "enum": ["left", "right"],
                "default": "left",
                "scope": "instance",
                "description": "Select which FR3 arm to drive.",
            }
        else:
            cfg_props["robot_ip"] = {
                "type": "string",
                "title": "Robot IP",
                "scope": "instance",
                "description": "FR3 controller IP address.",
            }
        definition["configSchema"] = {
            "type": "object",
            "properties": cfg_props,
        }
        return [definition]

    def start(self):
        """Bundle lifecycle: never auto-stream on container restart."""

    def stop(self):
        self._stop()

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        if action == "config":
            return self._configure(args)
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt(True)
        if action == "resume":
            return self._halt(False)
        if action == "info":
            return self._info()
        return None

    def _configure(self, args):
        with self._lock:
            for key in ("confirm_motion", "arm", "robot_ip"):
                if key in args:
                    self._card_config[key] = args[key]
        return self._info()

    def _resolve_robot_ip(self, args) -> str:
        merged = {**self._card_config, **args}
        if merged.get("robot_ip"):
            return canonical_ip(merged["robot_ip"])
        if self._controller_configuration is not None:
            snap = self._controller_configuration.snapshot()
            arm_ips = snap[1] if isinstance(snap, tuple) and len(snap) >= 2 else {}
            arm = merged.get("arm") or ("left" if "left" in arm_ips else next(iter(arm_ips), None))
            if arm and arm in arm_ips:
                return canonical_ip(arm_ips[arm])
        cfg_ips = self._config.get("motion_arm_ips") or {}
        if isinstance(cfg_ips, dict) and cfg_ips:
            arm = merged.get("arm") or ("left" if "left" in cfg_ips else next(iter(cfg_ips), None))
            if arm and arm in cfg_ips:
                return canonical_ip(cfg_ips[arm])
        raise ValueError("robot_ip or configured arm is required to start FR3 servo")

    def _ensure_native_servo_locked(self):
        session = self._session
        if session is None:
            raise RuntimeError("FR3 servo session is not active")
        if self._servo_command_id is None:
            self._servo_command_id = session.start_servo(
                self._owner,
                max_speed_rad_s=MAX_JOINT_VELOCITY_RAD_S,
                watchdog_s=max(0.05, WATCHDOG_MS / 1000.0),
            )
        return session, self._servo_command_id

    def _announce_transition(self, event: str, reason: str):
        entry = {
            "event": event,
            "reason": reason,
            "robot_ip": self._robot_ip,
            "at_ms": int(time.time() * 1000),
        }
        with self._lock:
            self._last_transition = entry
            self._transitions.append(entry)
            if len(self._transitions) > 20:
                self._transitions = self._transitions[-20:]
        # Unthrottled operator-visible transition announcement.
        print(f"[fr3-servo] transition={event} reason={reason} robot_ip={self._robot_ip}", flush=True)
        log.warning("[fr3-servo] transition=%s reason=%s robot_ip=%s", event, reason, self._robot_ip)
        if self._on_transition is not None:
            self._on_transition(dict(entry))

    def _on_watchdog(self):
        with self._lock:
            self._hold_reason = "watchdog"
        self._announce_transition("held", "watchdog")
        self._slow_stop()

    def _on_abort(self):
        with self._lock:
            self._hold_reason = "abort"
        self._announce_transition("held", "abort")
        self._slow_stop()

    def _apply(self, values, gripper=None):
        resumed_from = None
        with self._lock:
            if self._hold_reason is not None:
                resumed_from = self._hold_reason
                self._hold_reason = None
        if resumed_from is not None:
            self._announce_transition("motion_resumed", f"first_command_after_{resumed_from}")
        if self._apply_fn is not None:
            self._apply_fn(list(values), gripper)
            return
        with self._lock:
            session, command_id = self._ensure_native_servo_locked()
        session.send_servo_target(self._owner, command_id, list(values))

    def _slow_stop(self):
        if self._stop_fn is not None:
            self._stop_fn()
            return
        with self._lock:
            session = self._session
            command_id, self._servo_command_id = self._servo_command_id, None
        if session is not None and command_id is not None:
            try:
                session.stop_motion(owner=self._owner, command_id=command_id)
            except Exception as exc:
                log.warning("[fr3-servo] stop_motion failed: %s", exc)

    def _start(self, args):
        if os.environ.get("FRANKA_MOTION_ENABLED", "1").strip().lower() in ("0", "false", "no", "off"):
            return {
                "state": "error",
                "message": "FRANKA_MOTION_ENABLED is disabled; continuous FR3 servo motion is blocked",
            }
        with self._lock:
            confirmed = (
                args.get("confirm_motion") is True
                or self._card_config.get("confirm_motion") is True
            )
        if not confirmed:
            return {
                "state": "error",
                "message": "Enable confirm_motion in the servo card configuration before starting continuous FR3 servo",
            }
        topic = (args.get("input_topic") or "").strip()
        if not topic:
            topic = (args.get("input_topics") or [""])[0].strip()
        if not topic:
            return {
                "state": "error",
                "message": "input_topic is required — wire a control/joint source to this card on the canvas",
            }
        try:
            robot_ip = self._resolve_robot_ip(args)
        except ValueError as exc:
            return {"state": "error", "message": str(exc)}

        if self._ros2 is None and self._apply_fn is None:
            return {"state": "error", "message": "no ROS context; cannot subscribe"}

        sink_kwargs = {}
        if self._clock is not None:
            sink_kwargs["clock"] = self._clock
        if self._wall_clock is not None:
            sink_kwargs["wall_clock"] = self._wall_clock
        sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=self._on_watchdog,
            on_abort=self._on_abort,
            **sink_kwargs,
        )

        with self._lock:
            if self._running:
                return {"state": "error", "message": f"already running on {self._input_topic}"}
            session = None
            if self._manager is not None:
                session = self._manager.acquire(robot_ip, self._owner)
            self._session = session
            self._robot_ip = robot_ip
            self._sink = sink
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._hold_reason = None
            self._last_transition = None
            self._transitions = []
            self._last_outcome = None
            self._rejects = []
            try:
                if self._ros2 is not None:
                    self._subscribe(topic)
                self._start_watchdog_locked()
            except Exception as exc:
                self._running = False
                self._sink = None
                self._input_topic = ""
                if self._manager is not None and session is not None:
                    self._manager.release(robot_ip, self._owner)
                self._session = None
                return {"state": "error", "message": str(exc)}
        return self._info()

    def _subscribe(self, topic: str):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._spin_stop = threading.Event()
        self._node = Node(
            f"franka_servo_{int(time.monotonic_ns() % 1_000_000_000)}",
            context=self._ros2.ctx_core,
        )
        self._node.create_subscription(String, topic, self._on_ros_message, qos)
        self._spin_thread = threading.Thread(
            target=self._spin_loop,
            args=(rclpy, self._spin_stop),
            name="fr3-servo-sub",
            daemon=True,
        )
        self._spin_thread.start()

    def _spin_loop(self, rclpy, stop_event: threading.Event):
        while not stop_event.is_set() and self._node is not None:
            try:
                rclpy.spin_once(self._node, timeout_sec=0.02)
            except Exception as exc:
                log.warning("[fr3-servo] ROS spin error: %s", exc)
                time.sleep(0.02)

    def _start_watchdog_locked(self):
        stop_event = self._spin_stop
        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop,
            args=(stop_event,),
            name="fr3-servo-watchdog",
            daemon=True,
        )
        self._watchdog_thread.start()

    def _watchdog_loop(self, stop_event: threading.Event):
        interval = max(0.02, WATCHDOG_MS / 4000.0)
        while not stop_event.wait(interval):
            with self._lock:
                sink = self._sink if (self._running and not self._paused) else None
            if sink is not None:
                try:
                    sink.tick()
                except Exception as exc:
                    log.warning("[fr3-servo] watchdog tick error: %s", exc)

    def _on_ros_message(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            with self._lock:
                self._record_reject(f"invalid_json: {exc}")
            return
        self.ingest(payload)

    def ingest(self, payload: dict):
        """Process one decoded motus.control/1 command dict (also callable in tests)."""
        with self._lock:
            if not self._running or self._paused or self._sink is None:
                return None
            outcome = self._sink.submit(payload)
        with self._lock:
            self._last_outcome = {
                "verdict": outcome.verdict.value,
                "reason": outcome.reason,
                "at_ms": int(time.time() * 1000),
            }
            if outcome.warnings:
                self._last_outcome["warnings"] = list(outcome.warnings)
            if outcome.verdict in (Verdict.REJECTED, Verdict.ABORTED):
                self._record_reject(f"{outcome.verdict.value}: {outcome.reason}")
        return outcome

    def _record_reject(self, entry: str):
        self._rejects.append(entry)
        if len(self._rejects) > 20:
            self._rejects = self._rejects[-20:]

    def _halt(self, pause: bool):
        with self._lock:
            if not self._running:
                return {"state": "idle", "message": "servo is not running"}
            self._paused = pause
            if pause:
                self._hold_reason = "pause"
        if pause:
            self._announce_transition("held", "pause")
            self._slow_stop()
        else:
            self._announce_transition("resume_armed", "awaiting_first_command")
        return self._info()

    def _stop(self):
        with self._lock:
            was_running = self._running
            self._running = False
            self._paused = False
            self._spin_stop.set()
            node, self._node = self._node, None
            spin_thread, self._spin_thread = self._spin_thread, None
            wd_thread, self._watchdog_thread = self._watchdog_thread, None
            session, self._session = self._session, None
            servo_cmd, self._servo_command_id = self._servo_command_id, None
            robot_ip = self._robot_ip
            self._sink = None
            self._input_topic = ""
        if was_running:
            if self._stop_fn is not None:
                self._stop_fn()
            elif session is not None and servo_cmd is not None:
                try:
                    session.stop_motion(owner=self._owner, command_id=servo_cmd)
                except Exception as exc:
                    log.warning("[fr3-servo] stop_motion failed: %s", exc)
        for thread in (spin_thread, wd_thread):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.5)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if self._manager is not None and session is not None and robot_ip:
            self._manager.release(robot_ip, self._owner)
        return self._info()

    def _info(self):
        with self._lock:
            state = "paused" if (self._running and self._paused) else ("running" if self._running else "idle")
            sink = self._sink
            return {
                "state": state,
                "robot_ip": self._robot_ip,
                "input": self._input_topic,
                "control_interface": dict(self._descriptor_raw),
                "committed_window_ms": int(1000.0 / self._expected_hz),
                "sink": sink.stats() if sink is not None else None,
                "last_outcome": dict(self._last_outcome) if self._last_outcome else None,
                "last_transition": dict(self._last_transition) if self._last_transition else None,
                "recent_transitions": list(self._transitions),
                "recent_rejects": list(self._rejects),
                "topic_in": [
                    {
                        "format": "control/joint",
                        "topic": self._input_topic,
                        "desc": "motus.control/1 joint_position commands",
                    }
                ],
                "topic_out": [],
            }
