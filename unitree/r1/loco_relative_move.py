"""Closed-loop relative displacement and heading control for Unitree R1-EDU.

Arbitration & hardware design
-----------------------------
1. **Bounded velocity lease (`COMMAND_LEASE_S = 1.0`)**:
   On R1's H2 `LocoClient`, `Move(..., continous_move=True)` commands a 10-day
   duration (`864000 s`). Like `unitree/r1/loco_servo.py`, this card sends every
   non-zero velocity through `SetVelocity(vx, vy, vyaw, COMMAND_LEASE_S)` and
   commands zero via `StopMove()`, so a wedged process or lost stop RPC still
   halts on the robot's own controller within `COMMAND_LEASE_S`.
2. **R1 legged deadbands (`min_translation_speed=0.4`, `min_rotation_speed=1.0`)**:
   Standing still on R1 (`r1_sz`), commands below `0.4 m/s` linear or `1.0 rad/s`
   yaw are accepted (`ret=0`) and produce zero motion. Defaults are set above
   those floors (`0.5 m/s` linear, `1.2 rad/s` yaw) so the controller never sits
   in a deadband until stall timeout.
3. **Four-card chassis arbitration**:
   - Starting a `move` pauses a running `loco_servo` stream first (after
     validating arguments, busy/fault state, and non-zero target, so no-op or
     rejected calls never brake an active policy).
   - `can_start` verifies `loco` has no continuous move in flight and
     `switch_mode` has no posture transition running.
   - `dispatch_base` intercepts peer base commands while a point task is active
     or faulted: stopping/interrupt actions (`stop_move`, `emergency_stop`,
     `interrupt_motion`, `interrupt_all`) cancel this task first; read-only
     queries (`get_current_mode`, `status`, `info`) and stream braking (`pause`,
     `config`) pass through; conflicting base motions are refused cleanly.
4. **ACP completion ordering**:
   When dispatched over HTTP `tools/call`, `arm_response_gate(action_id)` +
   `response_sent(action_id)` hold the `/api/acp/complete` POST until the MCP
   response carrying `action_id` has flushed to Agent Core (with a bounded 2 s
   fallback), preventing fast-failing jobs from racing ahead of pending-action
   registration.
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

try:
    from .loco_servo import COMMAND_LEASE_S, STANDING_FSM
    from .relative_feedback import (
        MotionSafety,
        R1_DEFAULT_SPEED,
        R1_DEFAULT_YAW_SPEED,
        R1_MIN_VX,
        R1_MIN_WZ,
        R1_VX_LIMIT,
        R1_WZ_LIMIT,
        RelativeController,
        SafetyViolation,
    )
except ImportError:
    from loco_servo import COMMAND_LEASE_S, STANDING_FSM
    from relative_feedback import (
        MotionSafety,
        R1_DEFAULT_SPEED,
        R1_DEFAULT_YAW_SPEED,
        R1_MIN_VX,
        R1_MIN_WZ,
        R1_VX_LIMIT,
        R1_WZ_LIMIT,
        RelativeController,
        SafetyViolation,
    )


RESPONSE_GATE_TIMEOUT_S = 2.0


class MotionTrace:
    """Bounded live ring buffer plus full history on error; no per-tick stdout."""

    def __init__(self, initial: dict, target: dict, settings: dict):
        self.started = time.monotonic()
        self.wall_time = time.time()
        self.records: deque = deque(maxlen=400)
        self.total = 0
        self.all_records: list[dict] = []
        self.initial = dict(initial)
        self.target = dict(target)
        self.settings = settings

    def add(self, event: str, **fields) -> dict:
        now = time.monotonic()
        record = dict(event=event, elapsed_s=now - self.started, **fields)
        self.records.append(record)
        self.all_records.append(record)
        self.total += 1
        return record

    def export(self, full: bool = False) -> dict:
        def clean(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {key: clean(item) for key, item in value.items()}
            if isinstance(value, (list, tuple, deque)):
                return [clean(item) for item in value]
            return value

        return clean(
            dict(
                version=1,
                started_unix_s=self.wall_time,
                started_monotonic_s=self.started,
                time_basis="local_callback_receive; body_velocity_imu_integrated",
                initial=self.initial,
                requested_target=self.target,
                settings=self.settings,
                record_count=self.total,
                dropped_records=0 if full else max(0, self.total - len(self.records)),
                records=self.all_records if full else list(self.records),
            )
        )


class R1RelativeBackend:
    """Drives R1 through `RpcProxy` with bounded `SetVelocity` leases and `StopMove`."""

    COMMAND_DURATION = COMMAND_LEASE_S

    def __init__(self, client, feedback, close=None, command_duration: float = COMMAND_LEASE_S):
        if (
            isinstance(command_duration, bool)
            or not math.isfinite(float(command_duration))
            or not 0.2 <= float(command_duration) <= 2.0
        ):
            raise ValueError("command_duration must be finite and within [0.2, 2.0] seconds")
        self.client = client
        self.feedback = feedback
        self._close = close
        self.COMMAND_DURATION = float(command_duration)

    def snapshot(self) -> dict:
        return self.feedback.snapshot()

    def health(self) -> dict:
        health_fn = getattr(self.feedback, "health", None)
        return health_fn() if callable(health_fn) else {}

    def command(self, vx: float, vy: float, vyaw: float) -> int:
        if vx == 0.0 and vy == 0.0 and vyaw == 0.0:
            stop_fn = getattr(self.client, "StopMove", None)
            if callable(stop_fn):
                return stop_fn()
        return self.client.SetVelocity(float(vx), float(vy), float(vyaw), self.COMMAND_DURATION)

    def close(self) -> None:
        if self._close:
            self._close()


# Alias for test parity with G1's backend name.
PointBackend = R1RelativeBackend


class LocoRelativeMovePlugin:
    PREFIX = "loco_relative_move"
    TIMEOUT = 300
    MAX_MOTION_SECONDS = 120
    MIN_DISTANCE = 0.3
    MAX_DISTANCE = 5.0
    HANDOFF_TIMEOUT = 4.0

    def __init__(self, config: dict, loco, notify, can_start=None, admission=None):
        cfg = config or {}
        self.loco = loco
        self.notify = notify
        self.can_start = can_start
        self.admission = admission
        self._loco_servo = None
        self.diagnostics_dir = Path(
            cfg.get("diagnostics_dir", "/opt/phanthy-motus/data/relative_motion")
        )
        self.command_lock = threading.RLock()
        # Serialize callers across the entire handoff, including feedback wait.
        # The worker only takes command_lock so it can finish and confirm stop.
        self.handoff_lock = threading.RLock()
        self._response_gates_lock = threading.Lock()
        self._response_gates: dict[str, threading.Event] = {}
        self._gate_http_responses = False
        self.active: dict | None = None
        self._last_worker: threading.Thread | None = None
        self.faulted = False
        self.closed = False

        self.speed = float(cfg.get("translation_speed", R1_DEFAULT_SPEED))
        self.yaw_speed = float(cfg.get("rotation_speed", R1_DEFAULT_YAW_SPEED))
        self.min_speed = float(cfg.get("min_translation_speed", R1_MIN_VX))
        self.min_yaw_speed = float(cfg.get("min_rotation_speed", R1_MIN_WZ))
        self.stop_lead_s = float(cfg.get("stop_lead_s", 0.0))

        if not (
            math.isfinite(self.speed)
            and 0 < self.speed <= R1_VX_LIMIT
            and math.isfinite(self.yaw_speed)
            and 0 < self.yaw_speed <= R1_WZ_LIMIT
        ):
            raise ValueError(
                f"loco_relative_move speeds must be finite: translation (0,{R1_VX_LIMIT:g}], "
                f"rotation (0,{R1_WZ_LIMIT:g}]"
            )
        if not math.isfinite(self.min_speed) or not 0 < self.min_speed <= self.speed:
            raise ValueError("Minimum translation speed must be positive and no higher than translation_speed")
        if not math.isfinite(self.min_yaw_speed) or not 0 < self.min_yaw_speed <= self.yaw_speed:
            raise ValueError("Minimum rotation speed must be positive and no higher than rotation_speed")
        if isinstance(cfg.get("stop_lead_s", 0.0), bool) or not (
            math.isfinite(self.stop_lead_s) and 0.0 <= self.stop_lead_s <= 0.5
        ):
            raise ValueError("stop_lead_s must be finite and within [0.0, 0.5]")

        self.safety_config = dict(cfg.get("safety", {}))
        MotionSafety(self.speed, self.yaw_speed, self.safety_config)

    @property
    def busy(self) -> bool:
        return self.active is not None

    def enable_http_response_gate(self, enabled: bool = True) -> None:
        """Hold ACP completion callbacks until `response_sent(action_id)` fires."""
        self._gate_http_responses = bool(enabled)

    def response_sent(self, action_id: str) -> None:
        """Signal that the MCP HTTP response carrying `action_id` has flushed."""
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
            if gate is not None:
                gate.set()

    def set_loco_servo(self, servo) -> None:
        """Wire `loco_servo` so explicit relative moves pause a live velocity stream."""
        self._loco_servo = servo

    def _pause_loco_servo(self, reason: str = "") -> bool:
        """Hand the chassis over from a running policy stream to this explicit motion."""
        servo = getattr(self, "_loco_servo", None)
        if servo is None:
            return False
        try:
            pause_fn = getattr(servo, "pause_for_explicit_command", None)
            if callable(pause_fn):
                paused = bool(pause_fn(reason or "loco_relative_move.move"))
                if paused:
                    servo.dispatch("pause", {})
                return paused
            res = servo.dispatch("pause", {})
            return isinstance(res, dict) and res.get("state") == "paused"
        except Exception as exc:
            print(f"[loco_relative_move] Failed to pause loco_servo: {exc}", flush=True)
            return False

    def get_tools(self) -> list[dict]:
        return [
            {
                "name": self.PREFIX,
                "type": "actuator",
                "multiInstance": False,
                "description": (
                    "Unitree R1 closed-loop relative displacement and heading control using "
                    "495 Hz body-frame velocity integration + unwrapped IMU yaw feedback "
                    "(does not rely on broken rt/odommodestate.position). "
                    "Translates to the target and settles first, then rotates to the target "
                    "heading and re-verifies drift; never mixes translation and rotation. "
                    "Pauses loco_servo before moving, requires FSM=811 standing mode, and "
                    "stops/latches on stale feedback, tilt, overspeed, or attitude jumps. "
                    "Completion requires displacement error within 5% of target distance "
                    "and heading within 5 degrees, settled after stopping "
                    f"(R1 deadband floors: {self.min_speed:g} m/s linear, "
                    f"{self.min_yaw_speed:g} rad/s yaw)."
                ),
                "inputSchema": {
                    "type": "object",
                    "required": ["action"],
                    "properties": {
                        "action": {"type": "string", "enum": ["move", "stop_move"]},
                        "x": {
                            "type": "number",
                            "title": "X (m)",
                            "default": 0,
                            "minimum": -self.MAX_DISTANCE,
                            "maximum": self.MAX_DISTANCE,
                            "anyOf": [
                                {"const": 0},
                                {"minimum": self.MIN_DISTANCE},
                                {"maximum": -self.MIN_DISTANCE},
                            ],
                            "description": (
                                "Relative longitudinal displacement (m) in the starting body frame: "
                                "0 requests no longitudinal motion; nonzero absolute value must be "
                                "0.3–5.0 m. Positive forward, negative backward (same as loco vx)."
                            ),
                        },
                        "y": {
                            "type": "number",
                            "title": "Y (m, +left / -right)",
                            "default": 0,
                            "minimum": -self.MAX_DISTANCE,
                            "maximum": self.MAX_DISTANCE,
                            "anyOf": [
                                {"const": 0},
                                {"minimum": self.MIN_DISTANCE},
                                {"maximum": -self.MIN_DISTANCE},
                            ],
                            "description": (
                                "Relative lateral displacement (m) in the starting body frame: "
                                "positive left, negative right (same as loco vy). 0 requests no "
                                "lateral motion; nonzero absolute value must be 0.3–5.0 m."
                            ),
                        },
                        "angle": {
                            "type": "integer",
                            "title": "Angle (°)",
                            "enum": [0, 30, 60, 90, 180],
                            "default": 0,
                            "description": (
                                "Final heading change from the starting IMU heading (degrees); "
                                "0 preserves the starting heading."
                            ),
                        },
                        "direction": {
                            "type": "string",
                            "enum": ["left", "right"],
                            "default": "left",
                            "description": "Turn direction: left uses positive vyaw, right uses negative vyaw.",
                        },
                    },
                    "x-action-params": {
                        "move": {
                            "params": ["x", "y", "angle", "direction"],
                            "description": (
                                "Closed-loop relative move: translate to relative (x, y), settle, "
                                "then rotate by angle in direction. Pure turns rotate directly. "
                                "Maximum execution time 120 seconds."
                            ),
                        },
                        "stop_move": {
                            "params": [],
                            "description": "Cancel the active relative pose goal and confirm physical stop.",
                        },
                    },
                    "x-hooks": {
                        "on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"},
                    },
                    "x-resource": "base",
                    "x-completion": {"actions": ["move"], "timeout": self.TIMEOUT},
                },
            }
        ]

    def plan(self, args: dict) -> dict:
        raw_x, raw_y = args.get("x", 0), args.get("y", 0)
        if isinstance(raw_x, bool) or isinstance(raw_y, bool):
            raise ValueError("x and y must be finite numbers")
        x, y = float(raw_x), float(raw_y)
        angle = args.get("angle", 0)
        direction = args.get("direction", "left")
        if not all(math.isfinite(v) for v in (x, y)):
            raise ValueError("x and y must be finite")
        for axis, distance in (("x", x), ("y", y)):
            if distance != 0 and not self.MIN_DISTANCE <= abs(distance) <= self.MAX_DISTANCE:
                raise ValueError(f"{axis} must be 0 or have an absolute value between 0.3 and 5 m")
        # Canvas enum controls may serialize numeric selections as strings.
        if isinstance(angle, bool):
            raise ValueError("angle must be 0, 30, 60, 90 or 180 degrees")
        try:
            angle = float(angle)
        except (ValueError, TypeError, OverflowError):
            raise ValueError("angle must be 0, 30, 60, 90 or 180 degrees") from None
        if angle not in (0, 30, 60, 90, 180):
            raise ValueError("angle must be 0, 30, 60, 90 or 180 degrees")
        angle = int(angle)
        if direction not in ("left", "right"):
            raise ValueError("direction must be left or right")
        return {
            "x": x,
            "y": y,
            "yaw": math.radians(angle) * (1 if direction == "left" else -1),
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self.handoff_lock:
            self._stop()

    def _stop(self) -> None:
        self.closed = True
        job = self.active
        worker = (job.get("worker") if job else None) or self._last_worker
        if job or self.faulted:
            self._cancel_and_stop()
        if worker and worker is not threading.current_thread():
            worker.join(12.0)
        close = getattr(self.loco, "close", None)
        if callable(close):
            close()

    def _info(self) -> dict:
        with self.command_lock:
            job = self.active
            state = (
                "moving"
                if job is not None
                else ("faulted" if self.faulted else ("stopped" if self.closed else "ready"))
            )
            feedback_health = {}
            health_fn = getattr(self.loco, "health", None)
            if callable(health_fn):
                try:
                    feedback_health = health_fn()
                except Exception as exc:
                    feedback_health = {"available": False, "error": str(exc)}
            return {
                "state": state,
                "busy": job is not None,
                "faulted": self.faulted,
                "active_action_id": job["id"] if job is not None else None,
                "translation_speed": self.speed,
                "min_translation_speed": self.min_speed,
                "rotation_speed": self.yaw_speed,
                "min_rotation_speed": self.min_yaw_speed,
                "stop_lead_s": self.stop_lead_s,
                "command_lease_s": getattr(self.loco, "COMMAND_DURATION", COMMAND_LEASE_S),
                "diagnostics_dir": str(self.diagnostics_dir),
                "feedback": feedback_health,
            }

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "info":
            return self._info()
        with self.handoff_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # Lifecycle state is separate from physical stop confirmation; keep
            # any unconfirmed stop latched internally to block subsequent moves.
            if self.busy or self.faulted:
                self._cancel_and_stop()
            return {"state": "idle"}
        if action == "stop_move":
            return self._cancel_and_stop()
        if action != "move":
            return None

        try:
            target = self.plan(args)
        except (ValueError, TypeError, OverflowError) as exc:
            return {"error": str(exc)}

        with self.command_lock:
            if self.closed:
                return {"error": "loco_relative_move is shut down"}
            if self.faulted:
                return {"error": "Previous stop was not confirmed; retry stop_move first"}
            if self.busy:
                return {"error": "loco_relative_move is already running"}
            if target["x"] == 0 and target["y"] == 0 and target["yaw"] == 0:
                return {"ret": 0, "state": "idle", "noop": True}

            if self.can_start:
                try:
                    ownership = self.can_start()
                except Exception as exc:
                    return {"error": f"Could not verify base ownership: {exc}"}
                if not isinstance(ownership, dict) or ownership.get("available") is not True:
                    return {
                        "error": "Base is busy or unconfirmed; stop existing loco/posture movement first",
                        "owner_state": ownership,
                    }

            try:
                admission = self._check_admission(force=True)
            except SafetyViolation as exc:
                return {"error": str(exc), "safety_reason": exc.reason, **exc.details}

            try:
                initial = self.loco.snapshot()
                safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                safety.check(initial, time.monotonic())
            except SafetyViolation as exc:
                return {"error": str(exc), "safety_reason": exc.reason, **exc.details}
            except Exception as exc:
                return {"error": str(exc)}

            # Pause a running velocity stream only after every admission and
            # feedback gate passes, so a move that is refused never brakes an
            # active navigation policy.
            preempted_servo = self._pause_loco_servo(
                f"loco_relative_move.move(x={target['x']}, y={target['y']}, yaw={target['yaw']:.3f})"
            )

            action_id = f"r1_point_{uuid4().hex[:8]}"
            response_gate = threading.Event()
            if not self._gate_http_responses:
                response_gate.set()
            with self._response_gates_lock:
                self._response_gates[action_id] = response_gate

            job = dict(
                id=action_id,
                cancel=threading.Event(),
                motion_done=threading.Event(),
                response_gate=response_gate,
                stop_confirmed=False,
                deadline=time.monotonic() + self.MAX_MOTION_SECONDS,
                initial=initial,
                safety=safety,
                admission=admission,
                last_admission_at=time.monotonic(),
            )
            self.active = job
            try:
                worker = threading.Thread(
                    target=self._run,
                    args=(job, target),
                    daemon=True,
                    name=f"r1_rel_move_{action_id}",
                )
                job["worker"] = worker
                self._last_worker = worker
                worker.start()
            except Exception:
                self.active = None
                with self._response_gates_lock:
                    self._response_gates.pop(action_id, None)
                raise

        out = {
            "ret": 0,
            "state": "moving",
            "action_id": job["id"],
            "target": target,
            "control": "closed_loop",
        }
        if preempted_servo:
            out["preempted_loco_servo"] = True
        return out

    def _check_admission(self, job: dict | None = None, force: bool = False) -> dict:
        # Cache periodic FSM reads briefly during the 20 Hz loop so RpcProxy is
        # not hit twice per 50 ms tick; startup always forces a fresh check.
        if not force and job is not None:
            now = time.monotonic()
            if now - job.get("last_admission_at", 0.0) < 0.5 and job.get("admission"):
                return job["admission"]
        try:
            state = self.admission() if self.admission else None
        except Exception as exc:
            raise SafetyViolation(
                "locomotion_not_ready", f"Could not verify locomotion FSM: {exc}"
            ) from exc
        if not isinstance(state, dict) or state.get("admitted") is not True:
            raise SafetyViolation(
                "locomotion_not_ready",
                f"Standing locomotion mode (FSM={STANDING_FSM}) required; use switch_mode lie2standup first",
                {"locomotion_admission": state},
            )
        if job is not None:
            job["admission"] = state
            job["last_admission_at"] = time.monotonic()
        return state

    def dispatch_base(self, plugin, action: str, args: dict):
        with self.handoff_lock:
            return self._dispatch_base(plugin, action, args)

    def _dispatch_base(self, plugin, action: str, args: dict):
        stopping = action in (
            "stop_move",
            "emergency_stop",
            "stop",
            "interrupt_motion",
            "interrupt_all",
        ) or (action == "switch_mode" and args.get("mode") == "emergency_stop")
        cancelled = None
        if stopping and (self.busy or self.faulted):
            cancelled = self._cancel_and_stop()

        querying = (
            action.startswith("get_")
            or action in ("list", "list_tags", "list_maps", "check", "status")
            or (action == "switch_mode" and args.get("mode") == "get_current_mode")
        )
        # `pause`, `info`, and `config` on peer cards (e.g. loco_servo's
        # `on_interrupt_motion` hook or runtime dry_run toggle) must never be
        # refused while this card holds the base, nor cancel this task.
        braking = action in ("pause", "info", "config")
        with self.command_lock:
            if (self.busy or self.faulted) and not stopping and not querying and not braking:
                return {"error": "loco_relative_move is running; stop it before another base action"}
            result = plugin.dispatch(action, args)
            if cancelled is not None and cancelled.get("ret") != 0:
                return {**cancelled, "peer_result": result}
            return result

    def cancel_and_stop(self) -> dict:
        with self.handoff_lock:
            return self._cancel_and_stop()

    def _cancel_and_stop(self) -> dict:
        with self.command_lock:
            job = self.active
            if job:
                job["cancel"].set()
            result = self._send_stop()
            if not job:
                stopped = result["ret"] == 0 and self._confirm_stop()
                if stopped:
                    try:
                        pose = self.loco.snapshot()
                        safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                        safety.check(pose, time.monotonic())
                        if max(abs(pose["roll"]), abs(pose["pitch"])) >= math.radians(
                            safety.config["tilt_threshold_deg"]
                        ):
                            stopped = False
                    except Exception:
                        stopped = False
                self.faulted = not stopped
                result.update(
                    state="idle" if stopped else "stop_failed",
                    stop_confirmed_by_feedback=stopped,
                )
                if not stopped:
                    result.update(ret=None, error="Stop could not be confirmed from fresh feedback")
        if job:
            # Never wait under command_lock: the worker needs it to send zero
            # and publish its terminal state.
            finished = job["motion_done"].wait(self.HANDOFF_TIMEOUT)
            with self.command_lock:
                stopped = finished and job["stop_confirmed"] and not self.faulted
                if not stopped:
                    self.faulted = True
                result.update(
                    ret=0 if stopped else None,
                    state="idle" if stopped else "stop_failed",
                    stop_confirmed_by_feedback=bool(finished and job["stop_confirmed"]),
                    error=(
                        None
                        if stopped
                        else "Cancelled motion did not release the base with a confirmed stop"
                    ),
                )
        return result

    def _save_diagnostics(self, action_id: str, status: str, result: dict) -> dict:
        """Persist full result locally and keep ACP payload well below 600 chars."""
        if status != "error" and not result.get("error"):
            result = {key: value for key, value in result.items() if key != "motion_trace"}
        payload = json.dumps(
            dict(action_id=action_id, status=status, result=result),
            ensure_ascii=True,
            allow_nan=False,
        )
        summary = {
            key: result[key]
            for key in ("safety_reason", "stop_confirmed_by_feedback")
            if key in result
        }
        if "error" in result and result["error"] is not None:
            summary["error"] = str(result["error"])[:120]
        for key in ("position_error_m", "position_error_ratio", "angle_error_deg", "phase"):
            if key in result:
                value = result[key]
                summary[key] = round(value, 4) if isinstance(value, float) else value

        temporary = None
        try:
            self.diagnostics_dir.mkdir(parents=True, exist_ok=True)
            destination = self.diagnostics_dir / f"{action_id}.json"
            temporary = destination.with_suffix(f".{uuid4().hex}.tmp")
            with temporary.open("x", encoding="utf-8") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, destination)
            summary["diagnostics_file"] = str(destination)
            if len(json.dumps(summary, ensure_ascii=True)) > 560:
                summary = dict(diagnostics_file=str(destination))
            if len(json.dumps(summary, ensure_ascii=True)) > 560:
                summary = dict(diagnostics="See container log for file path", action_id=action_id)
            if status == "error" or result.get("error"):
                print(
                    f"[RelativeMotion] action_id={action_id} status={status} "
                    f"error={summary.get('error')} diagnostics_file={destination}",
                    flush=True,
                )
        except Exception as exc:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass
            chunks = [payload[i : i + 700] for i in range(0, len(payload), 700)]
            print(
                f"[RelativeMotion] action_id={action_id} "
                f"diagnostics_write_failed={str(exc)[:160]} chunks={len(chunks)}",
                flush=True,
            )
            for index, chunk in enumerate(chunks):
                print(f"[RelativeMotionData] {action_id} {index + 1}/{len(chunks)} {chunk}", flush=True)
            summary["diagnostics_error"] = "File write failed; full numbered data in docker logs"
        return summary

    def _send_stop(self) -> dict:
        trace = self.active.get("trace") if self.active else None
        record = trace.add("stop_send", command=[0.0, 0.0, 0.0]) if trace else None
        started = time.monotonic()
        try:
            ret = self.loco.command(0.0, 0.0, 0.0)
            if record is not None:
                record.update(send_ret=ret, send_elapsed_s=time.monotonic() - started)
            return {
                "ret": ret,
                "state": "stop_pending" if ret == 0 else "stop_failed",
                "stop_acknowledged": False,
                "error": None if ret == 0 else f"Stop send failed: {ret}",
            }
        except Exception as exc:
            if record is not None:
                record.update(send_error=str(exc), send_elapsed_s=time.monotonic() - started)
            return {
                "ret": None,
                "state": "stop_failed",
                "error": str(exc),
                "stop_acknowledged": False,
            }

    def _confirm_stop(self) -> bool:
        deadline, stable = time.monotonic() + 3.0, None
        while time.monotonic() < deadline:
            with self.command_lock:
                if self._send_stop()["ret"] != 0:
                    return False
            try:
                pose = self.loco.snapshot()
            except Exception as exc:
                if self.active and self.active.get("trace"):
                    self.active["trace"].add("stop_feedback_error", error=str(exc))
                return False
            if self.active and self.active.get("trace"):
                self.active["trace"].add(
                    "stop_feedback", pose=dict(pose), stable_since_monotonic_s=stable
                )
            if (
                pose["speed"] <= RelativeController.STOP_SPEED
                and pose["angular_speed"] <= RelativeController.STOP_YAW_RATE
            ):
                if stable is None:
                    stable = time.monotonic()
                if pose["odom_stamp"] - stable >= 0.5:
                    return True
            else:
                stable = None
            time.sleep(0.05)
        return False

    def _run(self, job: dict, target: dict) -> None:
        status, result = "error", {}
        controller = RelativeController(
            job["initial"],
            target,
            self.speed,
            self.yaw_speed,
            time.monotonic(),
            min_speed=self.min_speed,
            min_yaw_speed=self.min_yaw_speed,
            stop_lead_s=self.stop_lead_s,
        )
        trace = MotionTrace(
            job["initial"],
            target,
            dict(
                translation_speed=self.speed,
                rotation_speed=self.yaw_speed,
                min_translation_speed=self.min_speed,
                min_rotation_speed=self.min_yaw_speed,
                stop_lead_s=self.stop_lead_s,
                safety=dict(job["safety"].config),
                deadline_monotonic_s=job["deadline"],
                command_duration_s=getattr(self.loco, "COMMAND_DURATION", None),
            ),
        )
        job["trace"] = trace
        trace.add(
            "start",
            absolute_target=dict(x=controller.x, y=controller.y, yaw=controller.yaw),
            locomotion_admission=job["admission"],
        )
        tick, previous_tick = None, None
        last_velocity = (0.0, 0.0, 0.0)
        try:
            while True:
                with self.command_lock:
                    if job["cancel"].is_set():
                        break
                    now = time.monotonic()
                    tick = trace.add(
                        "control",
                        phase=controller.phase,
                        loop_interval_s=None if previous_tick is None else now - previous_tick,
                        previous_command=list(last_velocity),
                    )
                    previous_tick = now
                    if now >= job["deadline"]:
                        raise TimeoutError("Relative movement deadline expired")
                    tick["locomotion_admission"] = self._check_admission(job=job, force=False)
                    snapshot_started = time.monotonic()
                    pose = self.loco.snapshot()
                    observed = time.monotonic()
                    tick.update(
                        pose=dict(pose),
                        snapshot_elapsed_s=observed - snapshot_started,
                        odom_age_s=observed - pose["odom_stamp"],
                        feedback_source=pose.get("feedback_source", "rt/odommodestate"),
                    )
                    if all(math.isfinite(pose.get(key, float("nan"))) for key in ("x", "y", "yaw")):
                        controller.update_error(pose)
                        tick["error"] = dict(controller.error)
                        result["error_sample"] = dict(
                            basis="latest_control_feedback_not_final_pose",
                            odom_receive_monotonic_s=pose["odom_stamp"],
                        )
                    try:
                        job["safety"].check(pose, time.monotonic())
                    except SafetyViolation as exc:
                        if exc.reason == "attitude_jump":
                            controller.update_error(pose)
                            result["error_sample"] = {
                                "basis": "safety_trigger_feedback_not_final_pose",
                                "odom_receive_monotonic_s": pose["odom_stamp"],
                            }
                        raise
                    velocity, done = controller.step(pose, now)
                    tick.update(
                        command=list(velocity),
                        phase_after_step=controller.phase,
                        error=dict(controller.error),
                        done=done,
                    )
                    send_started = time.monotonic()
                    try:
                        ret = self.loco.command(*velocity)
                        tick["send_ret"] = ret
                    finally:
                        tick["send_elapsed_s"] = time.monotonic() - send_started
                    last_velocity = velocity
                    if ret != 0:
                        raise RuntimeError(f"Velocity send failed: {ret}")
                    if done:
                        status = "completed"
                        break
                # 50 Hz (20 ms) control cadence keeps single-tick advance at
                # 0.4 m/s down to 8 mm — well inside the 1.5 cm (5%) tolerance
                # band on the shortest 0.3 m target.
                job["cancel"].wait(0.02)
            if job["cancel"].is_set():
                status = "cancelled"
        except Exception as exc:
            trace.add("exception", error=str(exc), exception_type=type(exc).__name__)
            if tick is not None:
                tick["exception"] = str(exc)
            result["error"] = str(exc)
            job["cancel"].set()
            if isinstance(exc, SafetyViolation):
                result["safety_reason"] = exc.reason
                result.update(exc.details)
                if "odom_heading_jump" in result:
                    result["odom_heading_jump"]["commanded_vyaw_rad_s"] = last_velocity[2]
        finally:
            if status != "completed":
                stopped = self._confirm_stop()
                if not stopped:
                    status = "error"
                    result.setdefault("error", "Stop could not be confirmed from fresh feedback")
            else:
                stopped = True  # Controller already observed 0.5 s settled zero-speed feedback.
            result.update(controller.error)
            result["stop_confirmed_by_feedback"] = stopped
            trace.add(
                "terminal",
                status=status,
                stop_confirmed_by_feedback=stopped,
                error=result.get("error"),
            )
            if status == "error" or result.get("error"):
                result["motion_trace"] = trace.export(full=True)
            result["target"] = dict(x=controller.x, y=controller.y, yaw=controller.yaw)
            summary = self._save_diagnostics(job["id"], status, result)
            with self.command_lock:
                self.faulted = not stopped or "safety_reason" in result
                job["stop_confirmed"] = stopped
                if self.active is job:
                    self.active = None
                job["motion_done"].set()
            gate = job.get("response_gate")
            if gate is not None:
                gate.wait(RESPONSE_GATE_TIMEOUT_S)
            with self._response_gates_lock:
                self._response_gates.pop(job["id"], None)
            self.notify(job["id"], status, summary, tool=self.PREFIX)
