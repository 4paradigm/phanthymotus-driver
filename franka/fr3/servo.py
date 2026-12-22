#!/usr/bin/env python3
"""Continuous joint control for Franka FR3 — motus.control/1 servo card.

`joint_control` in device.py is the call-shaped path: one absolute target per
`tools/call`, an ACP completion, and a bounded move per request. This card is the
stream-shaped path (`motus.control/1`): it subscribes to `control/joint` on
`ros2.executor_core`, validates every incoming command through
`common.control.ControlSink`, forwards surviving targets to the native 1 kHz
FR3 streaming servo (and Franka Hand gripper when enabled), and publishes
matching `state/joint` feedback from the same descriptor source.
"""

from __future__ import annotations

import json
import logging
import math
import threading
import time

from common.control import ControlSink, Outcome, Verdict, parse_descriptor
from common.vendor_runtime import action_schema, tool

try:
    from hardware import (
        DEFAULT_GRIPPER_SPEED_M_S,
        JOINT_LOWER,
        JOINT_MARGIN,
        JOINT_UPPER,
        MAX_JOINT_SPEED_RAD_S,
        canonical_ip,
    )
except ImportError:
    from franka.fr3.hardware import (
        DEFAULT_GRIPPER_SPEED_M_S,
        JOINT_LOWER,
        JOINT_MARGIN,
        JOINT_UPPER,
        MAX_JOINT_SPEED_RAD_S,
        canonical_ip,
    )

log = logging.getLogger(__name__)

ARM_JOINT_NAMES = tuple(f"fr3_joint{i}" for i in range(1, 8))
GRIPPER_JOINT_NAME = "fr3_gripper"
ARM_DOF = 7
DEFAULT_EXPECTED_HZ = 30.0
MAX_HZ = 100.0
# Initial FR3 timing estimates based on the RM75 and Tianyi defaults. Measure
# source offset, observation age and command gaps before accepting a VLA setup.
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300
MAX_COMMAND_TTL_MS = WATCHDOG_MS
FUTURE_TOLERANCE_MS = 50
STATE_READY_TIMEOUT_S = 2.0
# Minimum spacing between native SERVO_START re-arms after a failed/rejected session.
NATIVE_REARM_INTERVAL_S = 1.0
STATE_MAX_AGE_MS = 500
# Exceeds Ros2Runtime's 0.1 s spin_once timeout so destroying a detached node
# does not race an active executor_core cycle and stop the core spin thread.
NODE_DESTROY_GRACE_S = 0.15
GRIPPER_OPEN_WIDTH_M = 0.08
# Physical Franka Hand closure rate at DEFAULT_GRIPPER_SPEED_M_S (0.02 m/s / 0.08 m = 0.25 /s).
GRIPPER_MAX_VELOCITY = DEFAULT_GRIPPER_SPEED_M_S / GRIPPER_OPEN_WIDTH_M  # normalized closure units / s
GRIPPER_MIN_DELTA_M = 0.004


def build_descriptor(
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    *,
    include_gripper: bool = True,
) -> dict:
    """Build the FR3 motus.control/1 descriptor (7-axis arm + optional 1-DOF Franka Hand)."""
    joint_names = list(ARM_JOINT_NAMES)
    lower = [lo + JOINT_MARGIN for lo in JOINT_LOWER]
    upper = [hi - JOINT_MARGIN for hi in JOINT_UPPER]
    max_velocity = [MAX_JOINT_SPEED_RAD_S] * ARM_DOF
    groups = [
        {"name": "arm", "offset": 0, "count": ARM_DOF, "unit": "rad", "resource": "arm"},
    ]
    if include_gripper:
        joint_names.append(GRIPPER_JOINT_NAME)
        lower.append(0.0)
        upper.append(1.0)
        max_velocity.append(GRIPPER_MAX_VELOCITY)
        groups.append(
            {"name": "gripper", "offset": ARM_DOF, "count": 1, "unit": "normalized", "resource": "arm"}
        )
    period = 1.0 / expected_hz
    max_delta = [speed * period for speed in max_velocity]
    descriptor = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": len(joint_names),
        "joint_names": joint_names,
        "units": (
            {"angle": "rad", "normalized": "0-1", "time": "s"}
            if include_gripper
            else {"angle": "rad", "time": "s"}
        ),
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_velocity,
            "max_delta_per_step": max_delta,
        },
        "groups": groups,
        "frame": "fr3_link0",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
            "max_command_ttl_ms": MAX_COMMAND_TTL_MS,
        },
        # This card has no measured force or torque limits in ControlSink.
        "force_torque": None,
    }
    # fr3.urdf is an arm-only 7-joint visualization chain without a Franka Hand
    # joint; only advertise urdf_ref when the descriptor matches it.
    if not include_gripper:
        descriptor["urdf_ref"] = "model"
    return descriptor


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
        gripper_manager=None,
        controller_configuration=None,
        clock=None,
        wall_clock=None,
    ):
        self._config = dict(config or {})
        self._namespace = (namespace or "franka").strip("/") or "franka"
        self._ros2 = ros2
        self._manager = manager
        self._gripper_manager = gripper_manager
        self._controller_configuration = controller_configuration
        self._clock = clock
        self._wall_clock = wall_clock

        servo_cfg = self._config.get("servo", {}) or {}
        self._expected_hz = float(servo_cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(self._expected_hz) or not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"servo.expected_hz must be in (0, {MAX_HZ}]")
        self._include_gripper = bool(servo_cfg.get("gripper", self._gripper_manager is not None))
        self._descriptor_raw = build_descriptor(
            self._expected_hz, include_gripper=self._include_gripper
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._state_topic = f"/{self._namespace}/{self.PREFIX}/state"

        # `_lock` guards state bookkeeping only — never blocking I/O or SDK waits,
        # so `stop`/`pause` never queue behind `start` or a slow write.
        self._lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._arm_target_lock = threading.Lock()
        self._gripper_target_lock = threading.Lock()

        self._card_config: dict = {}
        self._sink: ControlSink | None = None
        self._node = None
        self._state_pub = None
        self._input_topic = ""
        self._robot_ip = ""
        self._session = None
        self._gripper_session = None
        self._last_gripper_width_m: float | None = None
        self._uncollected_gripper_ids: list[str] = []
        self._servo_command_id: str | None = None
        self._last_native_end: dict | None = None
        self._last_rearm_at = float("-inf")
        self._rearm_blocked_until = 0.0
        self._quick_native_failures = 0
        self._callback_error_count = 0
        self._apply_error_count = 0
        self._owner = f"servo-{id(self)}"
        self._lifecycle_epoch = 0
        self._starting = False
        self._starting_robot_ip = ""
        self._stopping = False
        self._pause_pending = False
        self._abort_worker: threading.Thread | None = None
        self._running = False
        self._paused = False
        self._hold_reason: str | None = None
        self._last_outcome: dict | None = None
        self._rejects: list[str] = []

    def get_tools(self):
        extra_props = {
            "input_topic": {
                "type": "string",
                "description": "control/joint DDS topic to consume.",
            },
        }
        if self._controller_configuration is not None:
            extra_props["arm"] = {
                "type": "string",
                "enum": ["left", "right"],
                "description": "Arm selector when controller_configuration is active.",
            }
        else:
            extra_props["robot_ip"] = {
                "type": "string",
                "description": "FR3 controller IP (standalone mode without controller_configuration).",
            }
        schema = action_schema(
            {
                "pause": (
                    [],
                    "Stop driving the FR3 arm and hold the current pose while staying subscribed; resume continues.",
                ),
                "resume": ([], "Continue applying incoming motus.control/1 commands."),
            },
            extra_props,
        )
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "pause"},
            "on_interrupt_all": {"action": "pause"},
        }
        schema["x-is-dangerous"] = True
        schema["x-resource"] = list(self._descriptor.resources)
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
            topic_out=[
                {
                    "topic": self._state_topic,
                    "format": "state/joint",
                    "desc": (
                        "motus.control/1 8-DOF state (7 arm rad + 1 gripper normalized)"
                        if self._include_gripper
                        else "motus.control/1 7-DOF arm joint state (rad)"
                    ),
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
        if action == "info":
            return self._info()
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action in ("pause", "resume"):
            return self._halt(action == "pause")
        return None

    def _configure(self, args):
        updates: dict = {}
        if "confirm_motion" in args:
            val = args["confirm_motion"]
            if not isinstance(val, bool):
                raise ValueError("confirm_motion must be a boolean")
            updates["confirm_motion"] = val
        if self._controller_configuration is not None:
            if "robot_ip" in args and args["robot_ip"] is not None:
                raise ValueError(
                    "robot_ip is not configurable when controller_configuration is active; use arm"
                )
            if "arm" in args:
                arm = args["arm"]
                if not isinstance(arm, str) or arm not in ("left", "right"):
                    raise ValueError("arm must be 'left' or 'right'")
                updates["arm"] = arm
        else:
            if "arm" in args and args["arm"] is not None:
                raise ValueError(
                    "arm is only configurable when controller_configuration is active; use robot_ip"
                )
            if "robot_ip" in args:
                updates["robot_ip"] = canonical_ip(args["robot_ip"])
        with self._lock:
            if self._running or self._starting:
                raise ValueError("Cannot reconfigure FR3 servo while running; stop it first")
            self._card_config.update(updates)
        return self._info()

    def _resolve_robot_ip(self, args) -> str:
        with self._lock:
            merged = {**self._card_config, **args}
        if self._controller_configuration is not None:
            if merged.get("robot_ip") is not None:
                raise ValueError(
                    "robot_ip is not allowed when controller_configuration is active; select arm (left or right)"
                )
            snap = self._controller_configuration.snapshot()
            arm_ips = snap[1] if isinstance(snap, tuple) and len(snap) >= 2 else {}
            arm = merged.get("arm")
            if arm is None:
                arm = "left" if "left" in arm_ips else None
            if not isinstance(arm, str) or arm not in ("left", "right") or arm not in arm_ips:
                raise ValueError("Select a verified arm ('left' or 'right') before starting FR3 servo")
            return canonical_ip(arm_ips[arm])
        if merged.get("arm") is not None:
            raise ValueError("arm is only supported when controller_configuration is active; provide robot_ip")
        robot_ip = merged.get("robot_ip")
        if not robot_ip:
            raise ValueError("robot_ip is required to start FR3 servo")
        return canonical_ip(robot_ip)

    def _release_sessions(self, robot_ip: str, session, gripper_session):
        if self._manager is not None and session is not None and robot_ip:
            self._manager.release(robot_ip, self._owner)
        if self._gripper_manager is not None and gripper_session is not None and robot_ip:
            self._gripper_manager.release(robot_ip, self._owner)

    def _require_active_sink(self, sink):
        with self._lock:
            if not self._running or self._paused or self._sink is not sink:
                raise RuntimeError("Servo command was cancelled.")

    def _ensure_native_servo(self, sink):
        with self._lock:
            self._require_active_sink(sink)
            session, command_id = self._session, self._servo_command_id
        if session is None:
            raise RuntimeError("FR3 servo session is not active")
        if command_id is not None and hasattr(session, "motion"):
            ended_id = command_id
            try:
                current = session.motion(ended_id)
            except Exception as exc:
                current = {"status": "failed", "error": str(exc)}
            status = current.get("status")
            if status in ("succeeded", "cancelled", "failed", "rejected", "idle"):
                with self._lock:
                    self._require_active_sink(sink)
                    self._servo_command_id = None
                command_id = None
                # Collect the terminal record so RobotSession's bounded motion
                # table never fills up across native re-arms.
                if hasattr(session, "wait"):
                    try:
                        session.wait(ended_id, timeout=0)
                    except Exception:
                        pass
                log.warning("[fr3-servo] native servo session ended: status=%s", status)
                with self._lock:
                    self._require_active_sink(sink)
                    self._last_native_end = {
                        "status": status,
                        "error": current.get("error"),
                        "at_ms": int(time.time() * 1000),
                    }
                    if status in ("failed", "rejected"):
                        now = time.monotonic()
                        quick = now - self._last_rearm_at < NATIVE_REARM_INTERVAL_S
                        if quick and self._quick_native_failures >= 1:
                            self._rearm_blocked_until = now + NATIVE_REARM_INTERVAL_S
                            raise RuntimeError(
                                f"native servo {status}: {current.get('error') or 'unknown error'}"
                            )
                        self._quick_native_failures = self._quick_native_failures + 1 if quick else 0
        if command_id is None:
            now = time.monotonic()
            with self._lock:
                self._require_active_sink(sink)
                if now < self._rearm_blocked_until:
                    last_end = self._last_native_end or {}
                    raise RuntimeError(
                        f"native servo {last_end.get('status') or 'failed'}: "
                        f"{last_end.get('error') or 'unknown error'}"
                    )
                self._last_rearm_at = now
            command_id = session.start_servo(
                self._owner,
                max_speed_rad_s=MAX_JOINT_SPEED_RAD_S,
                watchdog_s=max(0.05, WATCHDOG_MS / 1000.0),
            )
            try:
                with self._lock:
                    self._require_active_sink(sink)
                    self._servo_command_id = command_id
            except RuntimeError:
                # A native start already in flight can finish after pause/stop.
                session.stop_motion(owner=self._owner, command_id=command_id)
                raise
        return session, command_id

    def _on_watchdog(self):
        with self._lock:
            already_held = self._hold_reason == "watchdog"
            self._hold_reason = "watchdog"
        if not already_held:
            log.warning("[fr3-servo] transition=held reason=watchdog robot_ip=%s", self._robot_ip)

    def _on_abort(self, reason="abort"):
        with self._lock:
            if not self._running or self._paused:
                return
            self._hold_reason = reason
            if reason == "partial_frame":
                self._paused = True
            if self._abort_worker is not None:
                return
            session, grip = self._session, self._gripper_session
            command_id, self._servo_command_id = self._servo_command_id, None
            worker = threading.Thread(
                target=self._finish_abort,
                args=(session, grip, command_id),
                name="fr3-servo-abort",
                daemon=True,
            )
            self._abort_worker = worker
            worker.start()
        log.warning("[fr3-servo] transition=held reason=%s robot_ip=%s", reason, self._robot_ip)

    def _finish_abort(self, session, grip, command_id):
        try:
            self._stop_and_wait(session, grip, command_id)
        finally:
            with self._lock:
                self._abort_worker = None

    def _prepare_gripper(self, closure: float):
        """Validate gripper readiness and compute target width_m before moving the arm."""
        with self._lock:
            grip = self._gripper_session
            last_width = self._last_gripper_width_m
        if grip is None:
            raise RuntimeError("Franka Hand gripper session is not active")
        snap = grip.snapshot()
        if not snap.get("connected") or not snap.get("control_ready"):
            raise RuntimeError(
                snap.get("control_error")
                or snap.get("error")
                or "Franka Hand gripper is not connected/control_ready"
            )
        max_width = float(snap.get("max_width") or 0.0)
        if not math.isfinite(max_width) or max_width <= 0.0:
            raise RuntimeError("Franka Hand gripper max_width is unavailable (home gripper first)")
        max_width = min(max_width, GRIPPER_OPEN_WIDTH_M)
        clamped = max(0.0, min(1.0, float(closure)))
        target_width = round((1.0 - clamped) * max_width, 4)
        if last_width is not None and abs(target_width - last_width) < GRIPPER_MIN_DELTA_M:
            return None
        motion = snap.get("motion") or {}
        if motion.get("status") in ("submitted", "accepted", "running", "stopping"):
            raise RuntimeError("Franka Hand is busy; changed gripper target rejected.")
        return grip, target_width

    def _collect_gripper_motions(self, grip):
        """Non-blocking collection of terminal gripper motion records (256-entry cap)."""
        if grip is None:
            return
        with self._lock:
            pending = list(self._uncollected_gripper_ids)
        if not pending:
            return
        remaining: list[str] = []
        for cmd_id in pending:
            terminal = True
            if hasattr(grip, "motion"):
                try:
                    status = (grip.motion(cmd_id) or {}).get("status")
                    terminal = status in ("succeeded", "cancelled", "failed", "rejected", "idle")
                except Exception:
                    terminal = True
            if terminal:
                if hasattr(grip, "wait"):
                    try:
                        grip.wait(cmd_id, timeout=0)
                    except Exception:
                        pass
            else:
                remaining.append(cmd_id)
        with self._lock:
            collected = set(pending) - set(remaining)
            self._uncollected_gripper_ids = [
                cid for cid in self._uncollected_gripper_ids if cid not in collected
            ]

    def _dispatch_gripper(self, grip, target_width: float):
        self._collect_gripper_motions(grip)
        cmd_id = grip.command(
            self._owner,
            "set_position",
            width_m=target_width,
            speed_m_s=DEFAULT_GRIPPER_SPEED_M_S,
            speed_source="config",
            timeout_s=5.0,
        )
        with self._lock:
            self._last_gripper_width_m = target_width
            if isinstance(cmd_id, str) and cmd_id:
                self._uncollected_gripper_ids.append(cmd_id)

    def _stop_gripper(self, grip, *, wait_timeout: float = 0.0):
        if grip is None:
            return
        self._collect_gripper_motions(grip)
        stop_id = None
        try:
            with self._gripper_target_lock:
                with self._lock:
                    self._last_gripper_width_m = None
                if hasattr(grip, "stop_gripper"):
                    res = grip.stop_gripper(self._owner)
                    if isinstance(res, dict):
                        stop_id = res.get("command_id")
                    elif isinstance(res, str):
                        stop_id = res
                elif hasattr(grip, "stop_motion"):
                    res = grip.stop_motion(owner=self._owner)
                    if isinstance(res, dict):
                        stop_id = res.get("command_id")
        except Exception as exc:
            log.warning("[fr3-servo] gripper stop failed: %s", type(exc).__name__)
        if isinstance(stop_id, str) and stop_id:
            with self._lock:
                self._uncollected_gripper_ids.append(stop_id)
            if wait_timeout > 0.0 and hasattr(grip, "wait"):
                try:
                    grip.wait(stop_id, timeout=wait_timeout)
                except Exception:
                    pass
        self._collect_gripper_motions(grip)

    def _state_vector_from(self, session, grip) -> tuple[list[float], int] | None:
        if session is None:
            return None
        arm_snap = session.snapshot()
        if not arm_snap.get("connected"):
            return None
        q = arm_snap.get("q") or []
        if len(q) != ARM_DOF or not all(math.isfinite(v) for v in q):
            return None
        values = [float(v) for v in q]
        arm_ts = arm_snap.get("capture_timestamp_ms")
        if not isinstance(arm_ts, (int, float)) or not math.isfinite(arm_ts) or arm_ts <= 0:
            return None
        stamp_ms = int(arm_ts)
        if self._include_gripper:
            if grip is None:
                return None
            grip_snap = grip.snapshot()
            if not grip_snap.get("connected"):
                return None
            width = grip_snap.get("width")
            max_width = grip_snap.get("max_width")
            if (
                width is None
                or max_width is None
                or not math.isfinite(float(width))
                or not math.isfinite(float(max_width))
                or float(max_width) <= 0.0
            ):
                return None
            denom = min(float(max_width), GRIPPER_OPEN_WIDTH_M)
            closure = max(0.0, min(1.0, 1.0 - float(width) / denom))
            values.append(closure)
            grip_ts = grip_snap.get("capture_timestamp_ms")
            if not isinstance(grip_ts, (int, float)) or not math.isfinite(grip_ts) or grip_ts <= 0:
                return None
            stamp_ms = min(stamp_ms, int(grip_ts))
        return values, stamp_ms

    def state_vector(self) -> tuple[list[float], int] | None:
        """Build the current proprioceptive state vector matching the descriptor."""
        with self._lock:
            session = self._session
            grip = self._gripper_session
        return self._state_vector_from(session, grip)

    def _read_fresh_baseline(
        self, session, grip, timeout_s: float = 0.0, *, cancel_epoch: int | None = None
    ) -> list[float]:
        """Return a fresh measured joint vector matching descriptor.dof, or raise RuntimeError."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            if cancel_epoch is not None:
                with self._lock:
                    if self._lifecycle_epoch != cancel_epoch:
                        raise RuntimeError("Servo start was cancelled")
            if session is not None:
                arm_snap = session.snapshot()
                arm_age = arm_snap.get("data_age_ms")
                arm_fresh = arm_age is None or (
                    isinstance(arm_age, (int, float)) and math.isfinite(arm_age) and arm_age <= STATE_MAX_AGE_MS
                )
                grip_fresh = True
                if self._include_gripper and grip is not None:
                    grip_age = grip.snapshot().get("data_age_ms")
                    grip_fresh = grip_age is None or (
                        isinstance(grip_age, (int, float)) and math.isfinite(grip_age) and grip_age <= STATE_MAX_AGE_MS
                    )
                state = self._state_vector_from(session, grip)
                if arm_fresh and grip_fresh and state is not None:
                    return state[0]
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "Fresh FR3 measured joint state is unavailable; verify FCI connection and gripper homing before starting servo"
                )
            time.sleep(0.02)

    def _publish_state(self):
        pub = self._state_pub
        if pub is None:
            return
        try:
            state = self.state_vector()
            if state is None:
                return
            values, stamp_ms = state
            from std_msgs.msg import String

            msg = String()
            msg.data = json.dumps(
                {
                    "schema": "motus.control/1",
                    "kind": "joint_state",
                    "dof": len(values),
                    "joint_names": list(self._descriptor_raw["joint_names"]),
                    "values": values,
                    "stamp_ms": stamp_ms,
                },
                ensure_ascii=False,
            )
            pub.publish(msg)
        except Exception as exc:
            self._record_callback_error("state_publish_error", exc)

    def _apply(self, sink, values, gripper=None):
        self._require_active_sink(sink)
        # Preflight gripper readiness and arm servo session, then dispatch the
        # gripper command before transmitting the arm target so a gripper
        # dispatch failure never sends an arm-only target on a rejected frame.
        pending_gripper = self._prepare_gripper(values[ARM_DOF]) if len(values) > ARM_DOF else None
        arm_targets = list(values[:ARM_DOF])
        session, command_id = self._ensure_native_servo(sink)
        if pending_gripper is not None:
            with self._gripper_target_lock:
                self._require_active_sink(sink)
                self._dispatch_gripper(*pending_gripper)
        try:
            self._send_arm_target_with_rearm(sink, session, command_id, arm_targets)
        except (RuntimeError, OSError, ValueError) as exc:
            if pending_gripper is None:
                raise
            self._on_abort("partial_frame")
            raise RuntimeError("Arm target failed after Hand submission; resume from fresh feedback") from exc
        resumed_from = None
        with self._lock:
            self._require_active_sink(sink)
            if self._hold_reason is not None:
                resumed_from = self._hold_reason
                self._hold_reason = None
        if resumed_from is not None:
            log.warning(
                "[fr3-servo] transition=motion_resumed reason=first_command_after_%s robot_ip=%s",
                resumed_from,
                self._robot_ip,
            )

    def _send_arm_target(self, sink, session, command_id, target):
        with self._arm_target_lock:
            self._require_active_sink(sink)
            session.send_servo_target(self._owner, command_id, target)

    def _send_arm_target_with_rearm(self, sink, session, command_id, target):
        try:
            self._send_arm_target(sink, session, command_id, target)
        except RuntimeError as exc:
            if "No active servo session" not in str(exc) and "no longer active" not in str(exc):
                raise
            with self._lock:
                self._require_active_sink(sink)
                self._servo_command_id = None
            session, command_id = self._ensure_native_servo(sink)
            self._send_arm_target(sink, session, command_id, target)

    def _slow_stop(self):
        with self._lock:
            if self._abort_worker is not None:
                return
            session = self._session
            grip = self._gripper_session
            command_id, self._servo_command_id = self._servo_command_id, None
        self._stop_and_wait(session, grip, command_id)

    def _stop_and_wait(self, session, grip, command_id):
        if session is not None and command_id is not None:
            try:
                session.stop_motion(owner=self._owner, command_id=command_id)
            except Exception as exc:
                log.warning("[fr3-servo] stop_motion failed: %s", type(exc).__name__)
        if grip is not None:
            self._stop_gripper(grip, wait_timeout=1.0)
        if session is not None and command_id is not None and hasattr(session, "wait"):
            try:
                session.wait(command_id, timeout=3.0)
            except Exception as exc:
                log.warning("[fr3-servo] stop confirmation failed: %s", type(exc).__name__)

    def _start(self, args):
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
            topics = args.get("input_topics") or [""]
            topic = (topics[0] or "").strip()
        if not topic:
            return {
                "state": "error",
                "message": "input_topic is required — wire a control/joint source to this card on the canvas",
            }
        if not topic.startswith("/"):
            return {
                "state": "error",
                "message": "input_topic must be an absolute ROS topic starting with '/'",
            }
        try:
            robot_ip = self._resolve_robot_ip(args)
        except (ValueError, RuntimeError) as exc:
            return {"state": "error", "message": str(exc)}

        if self._ros2 is None:
            return {"state": "error", "message": "no ROS context; cannot subscribe"}

        sink = self._new_sink()

        with self._lock:
            if self._running:
                return {"state": "error", "message": f"already running on {self._input_topic}"}
            if self._starting:
                return {"state": "error", "message": "servo start is already in progress"}
            if self._stopping:
                return {"state": "error", "message": "Previous servo session is still stopping"}
            self._starting = True
            self._starting_robot_ip = robot_ip
            self._lifecycle_epoch += 1
            epoch = self._lifecycle_epoch

        session = None
        gripper_session = None
        committed = False
        try:
            if self._manager is not None:
                try:
                    session = self._manager.acquire(robot_ip, self._owner)
                except Exception as exc:
                    return {"state": "error", "message": f"FR3 arm session unavailable: {exc}"}
            if self._include_gripper:
                if self._gripper_manager is None:
                    self._release_sessions(robot_ip, session, None)
                    return {
                        "state": "error",
                        "message": "Franka Hand gripper manager is unavailable for 8-DOF servo",
                    }
                try:
                    gripper_session = self._gripper_manager.acquire(robot_ip, self._owner)
                except Exception as exc:
                    self._release_sessions(robot_ip, session, None)
                    return {
                        "state": "error",
                        "message": f"Franka Hand gripper session unavailable: {exc}",
                    }

            try:
                baseline = self._read_fresh_baseline(
                    session, gripper_session, timeout_s=STATE_READY_TIMEOUT_S, cancel_epoch=epoch
                )
                sink.rebase(baseline)
            except Exception as exc:
                self._release_sessions(robot_ip, session, gripper_session)
                with self._lock:
                    cancelled = self._lifecycle_epoch != epoch
                if cancelled:
                    return self._info()
                return {"state": "error", "message": str(exc)}

            cancelled = False
            with self._lock:
                if self._lifecycle_epoch != epoch:
                    cancelled = True
                else:
                    self._session = session
                    self._gripper_session = gripper_session
                    self._last_gripper_width_m = None
                    self._uncollected_gripper_ids = []
                    self._robot_ip = robot_ip
                    self._sink = sink
                    self._input_topic = topic
                    self._running = True
                    self._starting = False
                    self._starting_robot_ip = ""
                    self._paused = False
                    self._hold_reason = None
                    self._last_outcome = None
                    self._rejects = []
                    self._last_native_end = None
                    self._last_rearm_at = float("-inf")
                    self._rearm_blocked_until = 0.0
                    self._quick_native_failures = 0
                    self._callback_error_count = 0
                    self._apply_error_count = 0
            if cancelled:
                self._release_sessions(robot_ip, session, gripper_session)
                return self._info()

            try:
                self._open(topic, epoch)
                committed = True
            except Exception as exc:
                with self._lock:
                    still_mine = self._lifecycle_epoch == epoch
                    if still_mine:
                        self._running = False
                        self._sink = None
                        self._input_topic = ""
                        self._session = None
                        self._gripper_session = None
                if still_mine:
                    self._release_sessions(robot_ip, session, gripper_session)
                    return {"state": "error", "message": str(exc)}
                return self._info()
        finally:
            if not committed:
                with self._lock:
                    self._starting = False
                    self._starting_robot_ip = ""
        return self._info()

    def _open(self, topic: str, epoch: int | None = None):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        node = Node(
            f"franka_servo_{int(time.monotonic_ns() % 1_000_000_000)}",
            context=self._ros2.ctx_core,
        )
        added = False
        try:
            node.create_subscription(String, topic, self._on_ros_message, qos)
            state_pub = node.create_publisher(String, self._state_topic, qos)
            node.create_timer(max(0.02, WATCHDOG_MS / 2000.0), self._tick)
            node.create_timer(max(1.0 / min(self._expected_hz, 30.0), 0.02), self._publish_state)
            self._ros2.executor_core.add_node(node)
            added = True
            with self._lock:
                if epoch is not None and self._lifecycle_epoch != epoch:
                    raise RuntimeError("Servo start was cancelled")
                self._node = node
                self._state_pub = state_pub
        except Exception:
            if added:
                if self._detach_node(node):
                    time.sleep(NODE_DESTROY_GRACE_S)
            self._destroy_node(node)
            raise

    def _detach_node(self, node) -> bool:
        executor = getattr(self._ros2, "executor_core", None)
        if executor is None:
            return False
        try:
            executor.remove_node(node)
            return True
        except Exception:
            return False

    @staticmethod
    def _destroy_node(node) -> None:
        try:
            node.destroy_node()
        except Exception:
            pass

    def _tick(self):
        if not self._command_lock.acquire(blocking=False):
            return
        try:
            with self._lock:
                sink = self._sink if (self._running and not self._paused) else None
            if sink is not None:
                try:
                    sink.tick()
                except Exception as exc:
                    self._record_callback_error("watchdog_error", exc)
        finally:
            self._command_lock.release()

    def _record_callback_error(self, kind: str, exc: Exception):
        with self._lock:
            self._callback_error_count += 1
            count = self._callback_error_count
            self._record_reject(f"{kind}: {type(exc).__name__}")
        # Sampled, payload-free warning so malformed DDS traffic cannot flood logs
        # or inject untrusted payload text/control characters.
        if count == 1 or count % 100 == 0:
            log.warning(
                "[fr3-servo] %s (%s, total=%d)", kind, type(exc).__name__, count
            )

    def _on_ros_message(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self._record_callback_error("invalid_json", exc)
            return
        # Never allow an unhandled exception to escape into ros2.executor_core.
        try:
            self.ingest(payload)
        except Exception as exc:
            self._record_callback_error("ingest_error", exc)

    def ingest(self, payload: dict):
        """Process one decoded motus.control/1 command dict (also callable in tests)."""
        with self._command_lock:
            with self._lock:
                if (not self._running or self._paused or self._sink is None
                        or self._abort_worker is not None):
                    return None
                sink = self._sink
            try:
                outcome = sink.submit(payload)
            except Exception as exc:
                self._record_callback_error("apply_error", exc)
                with self._lock:
                    self._apply_error_count += 1
                outcome = Outcome(Verdict.REJECTED, f"apply_error: {str(exc)[:200]}")
            with self._lock:
                if (self._sink is not sink or not self._running
                        or (self._paused and self._hold_reason != "partial_frame")):
                    return None
                self._last_outcome = {
                    "verdict": outcome.verdict.value,
                    "reason": outcome.reason[:256],
                    "at_ms": int(time.time() * 1000),
                }
                if outcome.warnings:
                    self._last_outcome["warnings"] = list(outcome.warnings)
                if outcome.verdict in (Verdict.REJECTED, Verdict.ABORTED):
                    self._record_reject(f"{outcome.verdict.value}: {outcome.reason}"[:256])
            return outcome

    def _record_reject(self, entry: str):
        self._rejects.append(entry)
        if len(self._rejects) > 20:
            self._rejects = self._rejects[-20:]

    def _new_sink(self) -> ControlSink:
        """Build a strict admission sink whose freshness boundary is now."""
        wall_now = self._wall_clock() if self._wall_clock is not None else int(time.time() * 1000)
        sink_kwargs = {
            "max_ttl_ms": MAX_COMMAND_TTL_MS,
            "future_tolerance_ms": FUTURE_TOLERANCE_MS,
            "require_observation": True,
            "min_stamp_ms": wall_now,
            "require_live_lease": True,
            "clamp_joint_velocity": True,
        }
        if self._clock is not None:
            sink_kwargs["clock"] = self._clock
        if self._wall_clock is not None:
            sink_kwargs["wall_clock"] = self._wall_clock
        sink = ControlSink(
            self._descriptor,
            lambda values, gripper: self._apply(sink, values, gripper),
            on_watchdog=self._on_watchdog,
            on_abort=self._on_abort,
            **sink_kwargs,
        )
        return sink

    def pause_for_robot(self, robot_ip: str | None) -> None:
        """Pause an active or starting servo stream on robot_ip before a call-shaped move."""
        with self._lock:
            active = (self._running and not self._paused) or self._starting
            target_ip = self._robot_ip if self._running else self._starting_robot_ip
            same_robot = not robot_ip or not target_ip or target_ip == robot_ip
        if active and same_robot:
            self._halt(True)

    def _halt(self, pause: bool):
        if not pause:
            return self._resume()
        with self._arm_target_lock, self._lock:
            if not self._running:
                if self._starting:
                    self._lifecycle_epoch += 1
                    return {"state": "idle", "message": "Cancelled pending servo start"}
                return {"state": "idle", "message": "servo is not running"}
            if self._pause_pending:
                return self._info()
            self._lifecycle_epoch += 1
            epoch = self._lifecycle_epoch
            self._paused = True
            self._pause_pending = True
            self._hold_reason = "pause"
        log.warning("[fr3-servo] transition=held reason=pause robot_ip=%s", self._robot_ip)
        try:
            self._slow_stop()
        finally:
            with self._lock:
                if self._lifecycle_epoch == epoch:
                    self._pause_pending = False
        return self._info()

    def _resume(self):
        if not self._command_lock.acquire(blocking=False):
            return {"state": "error", "message": "Previous servo command is still finishing."}
        try:
            with self._lock:
                if not self._running:
                    return {"state": "idle", "message": "servo is not running"}
                if self._pause_pending or self._abort_worker is not None:
                    return {"state": "error", "message": "Waiting for native stop confirmation"}
                session, grip, epoch = self._session, self._gripper_session, self._lifecycle_epoch
            try:
                baseline = self._read_fresh_baseline(session, grip, timeout_s=0.0)
                sink = self._new_sink()
                sink.rebase(baseline)
            except Exception as exc:
                return {"state": "error", "message": str(exc)}
            with self._lock:
                if not self._running or self._lifecycle_epoch != epoch:
                    return {"state": "idle", "message": "servo is not running"}
                self._sink = sink
                self._rearm_blocked_until = 0.0
                self._quick_native_failures = 0
                self._paused = False
        finally:
            self._command_lock.release()
        log.warning("[fr3-servo] transition=resume_armed reason=awaiting_first_command robot_ip=%s", self._robot_ip)
        return self._info()

    def _stop(self):
        with self._arm_target_lock, self._lock:
            if self._stopping:
                return {"state": "stopping"}
            self._stopping = True
            self._lifecycle_epoch += 1
            was_running = self._running
            self._running = False
            self._paused = False
            self._pause_pending = False
            node, self._node = self._node, None
            self._state_pub = None
            session, self._session = self._session, None
            gripper_session, self._gripper_session = self._gripper_session, None
            self._last_gripper_width_m = None
            servo_cmd, self._servo_command_id = self._servo_command_id, None
            abort_worker = self._abort_worker
            robot_ip = self._robot_ip
            self._sink = None
            self._input_topic = ""
        removed_at = None
        if node is not None and self._detach_node(node):
            removed_at = time.monotonic()
        if abort_worker is not None:
            abort_worker.join()
        elif was_running:
            self._stop_and_wait(session, gripper_session, servo_cmd)
        with self._command_lock:
            try:
                if node is not None:
                    if removed_at is not None:
                        remaining = NODE_DESTROY_GRACE_S - (time.monotonic() - removed_at)
                        if remaining > 0:
                            time.sleep(remaining)
                    self._destroy_node(node)
                self._release_sessions(robot_ip, session, gripper_session)
            finally:
                with self._lock:
                    self._uncollected_gripper_ids = []
                    self._stopping = False
        return self._info()

    def _info(self):
        with self._lock:
            if self._running and self._paused:
                state = "paused"
            elif self._running:
                state = "running"
            else:
                state = "idle"
            sink = self._sink
            return {
                "state": state,
                "robot_ip": self._robot_ip,
                "input": self._input_topic,
                "control_interface": dict(self._descriptor_raw),
                "committed_window_ms": int(1000.0 / self._expected_hz),
                "sink": sink.stats() if sink is not None else None,
                "apply_errors": self._apply_error_count,
                "last_outcome": dict(self._last_outcome) if self._last_outcome else None,
                "recent_rejects": list(self._rejects),
                "last_native_end": dict(self._last_native_end) if self._last_native_end else None,
            }
