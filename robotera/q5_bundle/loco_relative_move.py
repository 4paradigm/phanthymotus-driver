"""RobotEra Q5 closed-loop relative displacement and heading card (`loco_relative_move`).

Drives the Q5 differential wheeled chassis (`/wr1_base_drive_controller/cmd_vel`
zero-timestamp `TwistStamped` via the shared `BaseCommandRouter` CycloneDDS
publisher) using live wheel-encoder feedback from `/wr1_base_drive_controller/odom`
(`nav_msgs/msg/Odometry`). Maintains its own BEST_EFFORT subscription rather than
reusing `odom.py`'s snapshot so 10 Hz closed-loop control gets synchronous monotonic
timestamps and odom-generation reset tracking decoupled from sensor JSON publishing.

Safety & contract properties:
  * Enforces **<= 5% wheel-odometry relative displacement tolerance** (`0.05 * target_distance`,
    calibrated via `distance_scale` / `yaw_scale`) and **<= 5 deg heading tolerance**,
    confirmed after 0.5 s zero-speed settling.
  * Shares a single `/wr1_base_drive_controller/cmd_vel` publisher and mutex lease
    with `base_drive` so two cards never publish competing velocity streams;
    stopping from either card cancels and brakes the active owner.
  * Sends short bounded leases (`lease_s = 0.35 s` renewed at `10 Hz`) so the
    subprocess scheduler automatically emits zero-velocity stop frames if the
    control worker ever stalls.
  * Verifies Q5 `motion_manager == "active"`, `/xbot_state` `READY(3)` or
    `ACTIVE(4)`, and fresh `/joint_states` before admission and on every tick.
  * Holds `/api/acp/complete` behind `response_sent(action_id)` when dispatched
    over HTTP so fast failures never overtake Agent Core pending registration.
"""

from __future__ import annotations

from collections import deque
import json
import math
import os
from pathlib import Path
import threading
import time
from uuid import uuid4

from base_command import BaseCommandRouter, create_base_router, warn_on_mismatch
from control_contract import q5_active_status, q5_is_control_ready
from q5_acp import notify as _acp_notify
from q5_relative_math import (
    MAX_ANGLE_DEG,
    MAX_DISTANCE_M,
    MotionSafety,
    Q5OdomTracker,
    Q5RelativeController,
    SafetyViolation,
    plan_relative_move,
)

try:
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    _HAS_ROS2 = True
    _ODOM_QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
    )
except Exception:
    _HAS_ROS2 = False
    _ODOM_QOS = None

CARD = "loco_relative_move"
TYPE = "actuator"
ODOM_TOPIC = "/wr1_base_drive_controller/odom"
NODE_NAME = "q5_loco_relative_move_odom"
COMPLETION_TIMEOUT_S = 300
RESPONSE_GATE_TIMEOUT_S = 2.0


def _clean_json_value(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _clean_json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, deque)):
        return [_clean_json_value(v) for v in value]
    return value


class MotionTrace:
    """Bounded live ring buffer plus full history on error; no per-tick stdout."""

    def __init__(self, initial: dict, plan: dict, settings: dict):
        self.started = time.monotonic()
        self.wall_time = time.time()
        self.records: deque = deque(maxlen=400)
        self.total = 0
        self.all_records: list[dict] = []
        self.initial = dict(initial)
        self.plan = dict(plan)
        self.settings = dict(settings)

    def add(self, event: str, **fields) -> dict:
        now = time.monotonic()
        record = dict(event=event, elapsed_s=now - self.started, **fields)
        self.records.append(record)
        self.all_records.append(record)
        self.total += 1
        return record

    def export(self, full: bool = False) -> dict:
        return _clean_json_value(
            {
                "version": 1,
                "started_unix_s": self.wall_time,
                "started_monotonic_s": self.started,
                "feedback_source": ODOM_TOPIC,
                "initial": self.initial,
                "requested_plan": self.plan,
                "settings": self.settings,
                "record_count": self.total,
                "dropped_records": 0 if full else max(0, self.total - len(self.records)),
                "records": self.all_records if full else list(self.records),
            }
        )


class Plugin:
    PREFIX = CARD

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        executor,
        client,
        *,
        notify=None,
        gate_http_responses: bool = False,
        router: BaseCommandRouter | None = None,
    ):
        del namespace
        cfg = plugin_config or {}
        self._client = client
        self._executor = executor
        self._notify = _acp_notify if notify is None else notify

        self._max_linear = float(cfg.get("max_linear_x_mps", 0.50))
        self._max_angular_deg = float(cfg.get("max_angular_z_degps", 45.0))
        self._speed = float(cfg.get("speed_m_s", 0.25))
        self._min_speed = float(cfg.get("min_speed_m_s", 0.05))
        self._reverse_speed = float(cfg.get("reverse_speed_m_s", 0.18))
        self._reverse_correction_speed = float(cfg.get("reverse_correction_speed_m_s", 0.08))
        self._yaw_speed_deg = float(cfg.get("yaw_speed_deg_s", 25.0))
        self._min_yaw_speed_deg = float(cfg.get("min_yaw_speed_deg_s", 6.0))
        self._loop_hz = float(cfg.get("loop_hz", 10.0))
        self._lease_s = float(cfg.get("lease_s", 0.35))
        self._stop_lead_s = float(cfg.get("stop_lead_s", 0.0))
        self._max_motion_s = float(cfg.get("max_motion_s", 120.0))
        self._stop_confirm_timeout_s = float(cfg.get("stop_confirm_timeout_s", 2.5))
        self._handoff_timeout_s = float(cfg.get("handoff_timeout_s", 4.0))
        self._stop_speed = float(cfg.get("stop_speed_m_s", Q5RelativeController.STOP_SPEED))
        self._stop_yaw_rate = float(
            cfg.get("stop_yaw_rate_rad_s", Q5RelativeController.STOP_YAW_RATE)
        )
        self._settle_s = float(cfg.get("settle_s", Q5RelativeController.SETTLE_SECONDS))
        self._stall_s = float(cfg.get("stall_s", Q5RelativeController.STALL_SECONDS))
        self._distance_scale = float(cfg.get("distance_scale", 1.0))
        self._yaw_scale = float(cfg.get("yaw_scale", 1.0))
        self._diagnostics_dir = Path(
            cfg.get("diagnostics_dir", "/opt/phanthy-motus/data/relative_motion")
        )

        if not 0 < self._min_speed <= self._speed <= self._max_linear:
            raise ValueError("loco_relative_move requires 0 < min_speed_m_s <= speed_m_s <= max_linear_x_mps")
        if not 0 < self._reverse_speed <= self._max_linear:
            raise ValueError("loco_relative_move requires 0 < reverse_speed_m_s <= max_linear_x_mps")
        if not 0 < self._reverse_correction_speed <= self._speed:
            raise ValueError("loco_relative_move requires 0 < reverse_correction_speed_m_s <= speed_m_s")
        if not 0 < self._min_yaw_speed_deg <= self._yaw_speed_deg <= self._max_angular_deg:
            raise ValueError("loco_relative_move requires 0 < min_yaw_speed_deg_s <= yaw_speed_deg_s <= max_angular_z_degps")
        if self._loop_hz < 10.0 or self._lease_s <= 1.0 / self._loop_hz:
            raise ValueError("loco_relative_move requires loop_hz >= 10 and lease_s > 1 / loop_hz")
        if self._stop_speed <= 0 or self._stop_yaw_rate <= 0:
            raise ValueError("loco_relative_move requires stop_speed_m_s > 0 and stop_yaw_rate_rad_s > 0")
        if self._settle_s <= 0 or self._stall_s <= 0:
            raise ValueError("loco_relative_move requires settle_s > 0 and stall_s > 0")
        if not 0 <= self._stop_lead_s <= 1.0:
            raise ValueError("loco_relative_move requires 0 <= stop_lead_s <= 1")
        if not (
            self._max_motion_s > 0
            and self._stop_confirm_timeout_s > 0
            and self._handoff_timeout_s > 0
        ):
            raise ValueError(
                "loco_relative_move requires max_motion_s, stop_confirm_timeout_s "
                "and handoff_timeout_s > 0"
            )

        self._safety_cfg = dict(cfg.get("safety") or {})
        safety_probe = MotionSafety(self._speed, math.radians(self._yaw_speed_deg), self._safety_cfg)
        self._effective_safety_cfg = dict(safety_probe.config)

        feedback_timeout_s = self._effective_safety_cfg["feedback_timeout_s"]
        self.tracker = Q5OdomTracker(
            timeout=feedback_timeout_s,
            distance_scale=self._distance_scale,
            yaw_scale=self._yaw_scale,
        )

        # Shared /wr1_base_drive_controller/cmd_vel publisher settings are owned by
        # plugins.base_drive; only forward explicit overrides so warn_on_mismatch()
        # validates parity loudly instead of carrying dead config keys.
        publish_rate = float(cfg["publish_rate_hz"]) if "publish_rate_hz" in cfg else None
        stop_repetitions = int(cfg["stop_repetitions"]) if "stop_repetitions" in cfg else None
        frame_id = str(cfg["frame_id"]) if "frame_id" in cfg else None
        if router is None:
            router = create_base_router(
                executor,
                publish_rate=publish_rate,
                stop_repetitions=stop_repetitions,
                frame_id=frame_id,
            )
        else:
            warn_on_mismatch(
                router,
                publish_rate=publish_rate,
                stop_repetitions=stop_repetitions,
                frame_id=frame_id,
            )
        self._router = router
        self._router.register_cancel(CARD, self.cancel_and_stop)
        self._driver = self._router.driver

        self._odom_node = None
        self._ensure_odom_subscription()

        self._command_lock = threading.RLock()
        self._handoff_lock = threading.RLock()
        self._response_gates_lock = threading.Lock()
        self._response_gates: dict[str, threading.Event] = {}
        self._gate_http_responses = bool(gate_http_responses)
        self.active: dict | None = None
        self._last_worker: threading.Thread | None = None
        self.faulted = False
        self._fault_reason: str | None = None
        self.closed = False
        self._last_result: dict | None = None

    @property
    def busy(self) -> bool:
        return self.active is not None

    def response_sent(self, action_id: str) -> None:
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
            if gate is not None:
                gate.set()

    def get_tool(self) -> dict:
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": (
                "Closed-loop relative displacement and heading control for the RobotEra Q5 "
                "differential wheeled base using /wr1_base_drive_controller/odom wheel odometry. "
                "Aligns toward relative target (x, y), translates with <= 5% wheel-odometry relative "
                "displacement error (configurable distance_scale / yaw_scale for site calibration), "
                "settles to zero speed, then turns to cumulative angle within 5 degrees and "
                "re-verifies position. Shares single-publisher base arbitration with base_drive and "
                "latches faults on stale feedback, E-Stop/FSM loss, jumps, tilt, or unconfirmed stop."
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["move", "stop_move", "info"]},
                    "x": {
                        "type": "number",
                        "title": "X (m, +forward / -backward)",
                        "default": 0,
                        "minimum": -MAX_DISTANCE_M,
                        "maximum": MAX_DISTANCE_M,
                        "description": (
                            "Relative longitudinal coordinate (m) in the starting body frame: "
                            "positive forward, negative backward (0 or |distance| in [0.2, 5.0] m)."
                        ),
                    },
                    "y": {
                        "type": "number",
                        "title": "Y (m, +left / -right)",
                        "default": 0,
                        "minimum": -MAX_DISTANCE_M,
                        "maximum": MAX_DISTANCE_M,
                        "description": (
                            "Relative lateral coordinate (m) in the starting body frame: "
                            "positive left, negative right."
                        ),
                    },
                    "angle": {
                        "type": "number",
                        "title": "Signed turn (deg, +left / -right)",
                        "default": 0,
                        "minimum": -MAX_ANGLE_DEG,
                        "maximum": MAX_ANGLE_DEG,
                        "description": (
                            "Cumulative heading change after translation (degrees): "
                            "positive turns left (CCW), negative turns right (CW)."
                        ),
                    },
                },
                "x-action-params": {
                    "move": {
                        "params": ["x", "y", "angle"],
                        "description": (
                            "Drive Q5 to relative point (x, y) within <= 5% wheel-odometry displacement "
                            "error (see info().settings.calibration_status for distance_scale / yaw_scale), "
                            "settle, then turn by signed angle degrees within <= 5 deg."
                        ),
                    },
                    "stop_move": {
                        "params": [],
                        "description": (
                            "Cancel the active relative move and confirm physical stop; also "
                            "clears a latched stop fault once zero speed is confirmed."
                        ),
                    },
                    "info": {
                        "params": [],
                        "description": (
                            "Return current readiness, odometry health, calibration_status, "
                            "safety thresholds, and last_result."
                        ),
                    },
                },
                "x-resource": "base",
                "x-completion": {"actions": ["move"], "timeout": COMPLETION_TIMEOUT_S},
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop_move"},
                    "on_interrupt_all": {"action": "stop_move"},
                },
            },
        }

    def _check_q5_ready(self) -> dict:
        if self._client is None:
            raise SafetyViolation("q5_client_missing", "Q5 SDK client is unavailable")
        lifecycle_state = self._client.get_lifecycle_state()
        if lifecycle_state != "active":
            raise SafetyViolation(
                "lifecycle_not_active",
                f"Q5 motion_manager must be 'active' before base motion (got {lifecycle_state!r})",
                {"lifecycle_state": lifecycle_state},
            )
        ready, fsm = q5_is_control_ready(self._client)
        if not ready:
            raise SafetyViolation(
                "q5_fsm_not_ready",
                f"Q5 /xbot_state must be fresh and READY or ACTIVE (got {fsm.get('state_label')})",
                {"q5_fsm": fsm},
            )
        if not self._client.snapshot().get("fresh", False):
            raise SafetyViolation(
                "joint_state_unavailable",
                "Refusing Q5 base motion without fresh /joint_states",
            )
        return {"lifecycle_state": lifecycle_state, "q5_fsm": fsm}

    def _ensure_odom_subscription(self) -> None:
        if self._odom_node is not None or not (_HAS_ROS2 and self._executor is not None):
            return
        try:
            self._odom_node = Node(NODE_NAME)
            self._odom_node.create_subscription(
                Odometry, ODOM_TOPIC, self.tracker.update_ros_msg, _ODOM_QOS
            )
            self._executor.add_node(self._odom_node)
        except Exception as exc:
            print(f"[{CARD}] ROS2 odom subscription unavailable: {exc}", flush=True)
            self._odom_node = None

    def start(self) -> dict:
        with self._handoff_lock:
            if not self._driver.start():
                return {
                    "state": "error",
                    "safety_reason": "ros_unavailable",
                    "error": "Q5 CycloneDDS base publisher did not become ready within 5 s",
                }
            with self._command_lock:
                self.closed = False
            self._ensure_odom_subscription()
            return {"state": "ready"}

    def stop(self) -> dict:
        with self._handoff_lock:
            self.closed = True
            job = self.active
            worker = (job.get("worker") if job else None) or self._last_worker
            if job or self.faulted:
                self._cancel_and_stop()
            if worker and worker is not threading.current_thread():
                worker.join(8.0)
            self._router.release(CARD)
            if self._odom_node is not None and self._executor is not None:
                try:
                    self._executor.remove_node(self._odom_node)
                    self._odom_node.destroy_node()
                except Exception:
                    pass
                self._odom_node = None
            return {"state": "idle"}

    def _info(self) -> dict:
        with self._command_lock:
            job = self.active
            state = (
                "moving"
                if job is not None
                else ("faulted" if self.faulted else ("stopped" if self.closed else "ready"))
            )
            return {
                "state": state,
                "busy": job is not None,
                "faulted": self.faulted,
                "active_action_id": job["id"] if job is not None else None,
                "base_owner": self._router.active_owner(),
                "q5_fsm": q5_active_status(self._client),
                "odom": self.tracker.health(),
                "settings": {
                    "speed_m_s": self._speed,
                    "min_speed_m_s": self._min_speed,
                    "yaw_speed_deg_s": self._yaw_speed_deg,
                    "min_yaw_speed_deg_s": self._min_yaw_speed_deg,
                    "distance_scale": self._distance_scale,
                    "yaw_scale": self._yaw_scale,
                    "calibration_status": (
                        "default_uncalibrated"
                        if (self._distance_scale == 1.0 and self._yaw_scale == 1.0)
                        else "site_calibrated"
                    ),
                    "stop_lead_s": self._stop_lead_s,
                    "lease_s": self._lease_s,
                    "stop_confirm_timeout_s": self._stop_confirm_timeout_s,
                    "handoff_timeout_s": self._handoff_timeout_s,
                    "stop_speed_m_s": self._stop_speed,
                    "stop_yaw_rate_rad_s": self._stop_yaw_rate,
                    "settle_s": self._settle_s,
                    "stall_s": self._stall_s,
                    "safety": dict(self._effective_safety_cfg),
                },
                "last_result": self._last_result,
            }

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "info":
            return self._info()
        with self._handoff_lock:
            return self._dispatch_locked(action, args)

    def _dispatch_locked(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return self.start()
        if action == "stop":
            if self.busy or self.faulted:
                self._cancel_and_stop()
            return {"state": "idle"}
        if action == "stop_move":
            return self._cancel_and_stop()
        if action != "move":
            return None

        try:
            plan = plan_relative_move(args)
        except (ValueError, TypeError) as exc:
            return {"error": str(exc)}

        with self._command_lock:
            if self.closed:
                return {"error": "loco_relative_move is shut down"}
            if self.faulted:
                if self._fault_reason == "stop_unconfirmed":
                    return {
                        "error": "Previous stop was not confirmed; call stop_move first",
                        "fault_reason": self._fault_reason,
                    }
                return {
                    "error": (
                        f"Motion safety fault is latched ({self._fault_reason}); "
                        "call stop_move first to confirm safe idle state"
                    ),
                    "fault_reason": self._fault_reason,
                }
            if self.busy:
                return {"error": "loco_relative_move is already running"}
            if plan["noop"]:
                return {"ret": 0, "state": "idle", "noop": True}

            min_time = (
                plan["distance"] / max(self._speed, 1e-6)
                + abs(plan["angle_rad"]) / max(math.radians(self._yaw_speed_deg), 1e-6)
            )
            if min_time >= self._max_motion_s:
                return {"error": f"Goal exceeds {self._max_motion_s:g} s motion budget at configured speeds"}

            ok, owner = self._router.acquire(CARD)
            if not ok:
                return {
                    "error": f"Q5 base is busy (currently owned by '{owner}'); stop it first",
                    "active_owner": owner,
                }

            try:
                admission = self._check_q5_ready()
                initial = self.tracker.snapshot()
                safety = MotionSafety(
                    self._speed, math.radians(self._yaw_speed_deg), self._safety_cfg
                )
                safety.check(initial, float(self.tracker.clock()))
                if not self._driver.start():
                    raise SafetyViolation(
                        "ros_unavailable",
                        "Q5 CycloneDDS base publisher did not become ready within 5 s",
                    )
            except SafetyViolation as exc:
                self._router.release(CARD)
                return {"error": str(exc), "safety_reason": exc.reason, **exc.details}
            except Exception as exc:
                self._router.release(CARD)
                return {"error": str(exc)}

            action_id = f"q5_rel_{uuid4().hex[:10]}"
            response_gate = threading.Event()
            if not self._gate_http_responses:
                response_gate.set()
            with self._response_gates_lock:
                self._response_gates[action_id] = response_gate

            job = {
                "id": action_id,
                "cancel": threading.Event(),
                "motion_done": threading.Event(),
                "response_gate": response_gate,
                "stop_confirmed": False,
                "deadline": time.monotonic() + self._max_motion_s,
                "initial": initial,
                "safety": safety,
                "admission": admission,
            }
            self.active = job
            try:
                worker = threading.Thread(
                    target=self._run,
                    args=(job, plan),
                    daemon=True,
                    name=f"q5_rel_move_{action_id}",
                )
                job["worker"] = worker
                self._last_worker = worker
                worker.start()
            except Exception:
                self.active = None
                self._router.release(CARD)
                with self._response_gates_lock:
                    self._response_gates.pop(action_id, None)
                raise

        return {
            "ret": 0,
            "state": "moving",
            "action_id": action_id,
            "control": "closed_loop",
            "target": {"x": plan["x"], "y": plan["y"], "angle_deg": plan["angle_deg"]},
        }

    def cancel_and_stop(self) -> dict:
        with self._handoff_lock:
            return self._cancel_and_stop()

    def _send_zero(self) -> bool:
        try:
            return bool(self._driver.stop())
        except Exception:
            return False

    def _confirm_stop(self) -> bool:
        deadline = time.monotonic() + self._stop_confirm_timeout_s
        stable_since: float | None = None
        while time.monotonic() < deadline:
            if not self._send_zero():
                return False
            try:
                pose = self.tracker.snapshot()
            except Exception:
                return False
            if (
                pose["speed"] <= self._stop_speed
                and pose["angular_speed"] <= self._stop_yaw_rate
            ):
                if stable_since is None:
                    stable_since = pose["odom_stamp"]
                if pose["odom_stamp"] - stable_since >= self._settle_s:
                    return True
            else:
                stable_since = None
            time.sleep(0.05)
        return False

    def _cancel_and_stop(self) -> dict:
        cancelled_peer = self._router.cancel_other(CARD)
        with self._command_lock:
            job = self.active
            if job is not None:
                job["cancel"].set()
        # Send zero outside _command_lock so stop_move stays responsive even if
        # the control worker is waiting inside _driver.move().
        sent = self._send_zero()
        if job is None:
            stopped = sent and self._confirm_stop()
            with self._command_lock:
                self.faulted = not stopped
                self._fault_reason = None if stopped else "stop_unconfirmed"
                if stopped:
                    self._router.release(CARD)
            return {
                "ret": 0 if stopped else None,
                "state": "idle" if stopped else "stop_failed",
                "stop_confirmed_by_feedback": stopped,
                "cancelled_peer": cancelled_peer,
                "error": None if stopped else "Stop could not be confirmed from fresh Q5 odometry",
            }

        finished = job["motion_done"].wait(self._handoff_timeout_s)
        with self._command_lock:
            # A confirmed stop is a stop even when the worker also latched a
            # safety fault (e.g. E-stop mid-move); this stop_move is the explicit
            # acknowledgement that clears it, exactly as on the job-is-None path.
            stopped = bool(finished and job["stop_confirmed"])
            latched = self._fault_reason if self.faulted else None
            if stopped:
                self.faulted = False
                self._fault_reason = None
                self._router.release(CARD)
            else:
                self.faulted = True
                self._fault_reason = "stop_unconfirmed"
            reply = {
                "ret": 0 if stopped else None,
                "state": "idle" if stopped else "stop_failed",
                "stop_confirmed_by_feedback": stopped,
                "cancelled_peer": cancelled_peer,
                "error": None if stopped else "Cancelled Q5 motion did not confirm zero speed",
            }
            if stopped and latched:
                reply["fault_reason"] = latched
            return reply

    def _save_diagnostics(self, action_id: str, status: str, result: dict) -> dict:
        summary: dict = {}
        temporary = None
        try:
            cleaned_result = _clean_json_value(result)
            payload = json.dumps(
                {"action_id": action_id, "status": status, "result": cleaned_result},
                ensure_ascii=True,
                allow_nan=False,
            )
            summary = {
                k: cleaned_result[k]
                for k in ("safety_reason", "stop_confirmed_by_feedback", "corrections")
                if k in cleaned_result
            }
            if cleaned_result.get("error"):
                summary["error"] = str(cleaned_result["error"])[:120]
            for key in ("position_error_m", "position_error_ratio", "angle_error_deg", "phase"):
                if key in cleaned_result:
                    val = cleaned_result[key]
                    summary[key] = round(val, 4) if isinstance(val, float) else val

            self._diagnostics_dir.mkdir(parents=True, exist_ok=True)
            destination = self._diagnostics_dir / f"{action_id}.json"
            temporary = destination.with_suffix(f".{uuid4().hex}.tmp")
            with temporary.open("x", encoding="utf-8") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, destination)
            summary["diagnostics_file"] = str(destination)
            if len(json.dumps(summary, ensure_ascii=True)) > 560:
                summary = {"diagnostics_file": str(destination)}
        except Exception as exc:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass
            print(
                f"[{CARD}] action_id={action_id} diagnostics_write_failed={str(exc)[:160]}",
                flush=True,
            )
            summary["diagnostics_error"] = "File write failed; see container log"
        return summary

    def _run(self, job: dict, plan: dict) -> None:
        status = "error"
        result: dict = {}
        controller = None
        trace = None
        try:
            now0 = float(self.tracker.clock())
            controller = Q5RelativeController(
                job["initial"],
                plan,
                now0,
                speed=self._speed,
                min_speed=self._min_speed,
                reverse_speed=self._reverse_speed,
                reverse_correction_speed=self._reverse_correction_speed,
                yaw_speed=math.radians(self._yaw_speed_deg),
                min_yaw_speed=math.radians(self._min_yaw_speed_deg),
                stop_lead_s=self._stop_lead_s,
                stop_speed_m_s=self._stop_speed,
                stop_yaw_rate_rad_s=self._stop_yaw_rate,
                settle_s=self._settle_s,
                stall_s=self._stall_s,
            )
            trace = MotionTrace(
                job["initial"],
                plan,
                {
                    "speed_m_s": self._speed,
                    "min_speed_m_s": self._min_speed,
                    "yaw_speed_deg_s": self._yaw_speed_deg,
                    "min_yaw_speed_deg_s": self._min_yaw_speed_deg,
                    "distance_scale": self._distance_scale,
                    "yaw_scale": self._yaw_scale,
                    "stop_lead_s": self._stop_lead_s,
                    "lease_s": self._lease_s,
                    "loop_hz": self._loop_hz,
                },
            )
            job["trace"] = trace
            trace.add("start", target=controller.target, admission=job["admission"])
            period_s = 1.0 / self._loop_hz
            while True:
                with self._command_lock:
                    if job["cancel"].is_set():
                        break
                    if time.monotonic() >= job["deadline"]:
                        raise SafetyViolation("timeout", "Q5 relative move deadline expired")
                    self._check_q5_ready()
                    now = float(self.tracker.clock())
                    pose = self.tracker.snapshot()
                    controller.update_error(pose)
                    job["safety"].check(pose, now)
                    (vx, wz), done = controller.step(pose, now)
                    trace.add(
                        "tick",
                        phase=controller.phase,
                        command=[round(vx, 4), round(wz, 4)],
                        error=dict(controller.error),
                        done=done,
                    )
                # Publish outside _command_lock so stop_move / on_interrupt_motion
                # never stalls behind a slow or respawning CycloneDDS subprocess.
                if job["cancel"].is_set():
                    break
                if done:
                    self._send_zero()
                    status = "completed"
                    break
                if vx == 0.0 and wz == 0.0:
                    ok = self._send_zero()
                else:
                    ok = bool(self._driver.move(vx, wz, self._lease_s))
                if not ok:
                    raise SafetyViolation(
                        "ros_unavailable", "Failed to publish velocity to Q5 base subprocess"
                    )
                job["cancel"].wait(period_s)
            if job["cancel"].is_set() and status != "completed":
                status = "cancelled"
        except Exception as exc:
            if trace is not None:
                trace.add("exception", error=str(exc), type=type(exc).__name__)
            result["error"] = str(exc)
            job["cancel"].set()
            if isinstance(exc, SafetyViolation):
                result["safety_reason"] = exc.reason
                result.update(exc.details)
        finally:
            if status != "completed":
                stopped = self._confirm_stop()
                if not stopped:
                    status = "error"
                    result.setdefault("error", "Stop could not be confirmed from fresh Q5 odometry")
            else:
                stopped = True  # Controller already verified 0.5 s zero-speed settle.

            if controller is not None:
                result.update(controller.error)
                result["corrections"] = controller.corrections
                result["target"] = controller.target
            result["stop_confirmed_by_feedback"] = stopped
            result["odom_source"] = ODOM_TOPIC
            if trace is not None and (status == "error" or result.get("error")):
                result["motion_trace"] = trace.export(full=True)

            summary = self._save_diagnostics(job["id"], status, result)
            with self._command_lock:
                # Hold the base lease only if physical stop was NOT confirmed;
                # a confirmed stop releases the router so operator recovery or
                # base_drive is not permanently deadlocked, while self.faulted
                # still requires explicit stop_move on this card after safety trips.
                self.faulted = not stopped or "safety_reason" in result
                if not stopped:
                    self._fault_reason = "stop_unconfirmed"
                elif "safety_reason" in result:
                    self._fault_reason = str(result["safety_reason"])
                else:
                    self._fault_reason = None
                if stopped:
                    self._router.release(CARD)
                job["stop_confirmed"] = stopped
                self._last_result = {"status": status, **summary}
                if self.active is job:
                    self.active = None
                job["motion_done"].set()

            gate = job.get("response_gate")
            if gate is not None:
                gate.wait(RESPONSE_GATE_TIMEOUT_S)
            with self._response_gates_lock:
                self._response_gates.pop(job["id"], None)
            self._notify(job["id"], status, summary, CARD)


def make_plugin(
    plugin_config: dict,
    namespace: str,
    executor,
    client,
    router: BaseCommandRouter | None = None,
) -> Plugin:
    return Plugin(
        plugin_config, namespace, executor, client, gate_http_responses=True, router=router
    )
