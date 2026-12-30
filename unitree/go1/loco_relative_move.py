"""Closed-loop relative displacement and heading control card for Unitree Go1.

Reuses Go1's existing HIGHLEVEL UDP velocity control (`move` / `stop_move`) and
`HighState` telemetry (`position`, `velocity`, `yaw_speed`, `imu.rpy_rad`) via
the shared `client` (`SdkProxy` / `Go1HighSdkClient`).

Execution model:
- Targets `(x, y, angle, direction)` are defined in the robot's starting body
  frame (`+x` forward, `+y` left, `left` = positive counterclockwise yaw).
- Translation and rotation are strictly decoupled: never command linear and
  angular velocity together.
- For goals with translation: translate to `(x, y)`, command stop and confirm
  standstill over fresh advancing samples, then rotate to the final heading (and
  re-correct position drift if needed, up to bounded passes).
- For pure turns: rotate in place, settle, and correct any position drift beyond
  tolerance.
- Local safety checks abort and stop on missing/stale telemetry, non-standing
  `HighState.mode`, body tilt, odometry jumps/resets, overspeed, stall, or
  deadline expiration, and report terminal completion via ACP.
"""

from __future__ import annotations

import inspect
import math
from pathlib import Path
import threading
import time
from uuid import uuid4

from common.relative_motion import (
    BasePeerArbitrator,
    MotionSafety,
    MotionTrace,
    RelativeController,
    SafetyViolation,
    save_motion_diagnostics,
    wrap,
)
from common.snapshot_archive import CompletionGate, acp_notify as _common_acp_notify

CARD_LOCO_RELATIVE_MOVE = "loco_relative_move"

# Go1 HighState.mode values permitted to start / continue closed-loop motion:
#   0 = idle (Go1's default planted stand after stop_move() / watchdog expiry,
#       verified on unitree5990; LocoPlugin._POSTURE_SETTLED_MODES_LOCO still
#       excludes 0 while an explicit stand_up/recovery transition is pending),
#   1 = force_stand, 2 = walk, 6 = stand_up.
# Modes 5 (stand_down), 7 (damp), 8 (recovery), 10 (jump_yaw), 11 (straight_hand)
# are rejected.
ADMITTED_MODES = frozenset({0, 1, 2, 6})

_TROT_GAIT = 1
_DEFAULT_MAX_CORRECTIONS = 3


def acp_notify(action_id: str, status: str, result: dict,
               tool: str = CARD_LOCO_RELATIVE_MOVE) -> bool:
    """POST terminal ACP completion event via the shared repo helper (with retries)."""
    return _common_acp_notify(action_id, status, result, tool=tool, retries=2)


def _tool_names_and_actions(peer) -> tuple[str, set[str]]:
    tools = (
        peer.get_tools() if hasattr(peer, "get_tools") else (
            [peer.get_tool()] if hasattr(peer, "get_tool") else []
        )
    )
    names = [str(td.get("name")) for td in tools if isinstance(td, dict) and td.get("name")]
    actions: set[str] = set()
    for td in tools:
        if not isinstance(td, dict):
            continue
        props = (td.get("inputSchema") or {}).get("properties") or {}
        enum = (props.get("action") or {}).get("enum") or []
        actions.update(str(a) for a in enum)
    return (names[0] if names else type(peer).__name__), actions


def _accepts_snapshot(checker) -> bool:
    try:
        params = inspect.signature(checker).parameters
    except (TypeError, ValueError):
        return False
    if "snapshot" in params:
        return params["snapshot"].kind != inspect.Parameter.POSITIONAL_ONLY
    return any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())


class Go1PoseTracker:
    """Extracts, validates, and unwraps planar pose feedback from Go1 `snapshot()`."""

    def __init__(self, client, *, clock=time.monotonic, timeout: float = 0.5):
        self._client = client
        self._clock = clock
        self._timeout = float(timeout)
        self._lock = threading.Lock()
        self._last_yaw: float | None = None
        self._unwrapped = 0.0
        self._last_stamp: float | None = None
        self._last_seq: int | None = None
        self.odom_generation = 0

    def _reset_locked(self) -> None:
        self._last_yaw = None
        self._unwrapped = 0.0
        self._last_stamp = None
        self._last_seq = None
        self.odom_generation += 1

    def read_pose(self, snap: dict | None = None) -> tuple[dict, dict]:
        """Return `(pose, raw_snapshot)` or raise `SafetyViolation`."""
        if snap is None:
            snap = self._client.snapshot() if self._client is not None else {"fresh": False}
        now = self._clock()
        if not isinstance(snap, dict) or snap.get("fresh") is not True:
            raise SafetyViolation(
                "feedback_missing",
                "No fresh Go1 HighState telemetry (sport channel not acquired or STUB mode)",
            )
        stamp = snap.get("received_monotonic_s")
        if (isinstance(stamp, bool)
                or not isinstance(stamp, (int, float))
                or not math.isfinite(float(stamp))
                or float(stamp) <= 0.0):
            raise SafetyViolation(
                "feedback_invalid",
                "HighState snapshot lacks a valid UDP receive timestamp",
            )
        stamp = float(stamp)
        if now - stamp < -1e-6:
            raise SafetyViolation("feedback_invalid", "Feedback timestamp is in the future")
        if now - stamp > self._timeout:
            raise SafetyViolation(
                "feedback_stale",
                f"HighState telemetry is stale ({now - stamp:.3f}s > {self._timeout:.3f}s)",
            )

        imu = snap.get("imu")
        pos = snap.get("position")
        vel = snap.get("velocity")
        yaw_rate_raw = snap.get("yaw_speed")
        if not isinstance(imu, dict) or not isinstance(pos, (list, tuple)) or not isinstance(vel, (list, tuple)):
            with self._lock:
                self._reset_locked()
            raise SafetyViolation("feedback_invalid", "HighState is missing position/velocity/imu")

        quat = imu.get("quaternion_wxyz")
        if quat is not None:
            try:
                q_vals = [float(v) for v in list(quat)[:4]]
                if len(q_vals) < 4 or not all(math.isfinite(v) for v in q_vals):
                    raise ValueError("invalid quaternion")
                q_norm = math.hypot(*q_vals)
                if not 0.5 <= q_norm <= 1.5:
                    raise ValueError(f"quaternion norm {q_norm:.3f} out of range")
            except (TypeError, ValueError) as exc:
                with self._lock:
                    self._reset_locked()
                raise SafetyViolation(
                    "feedback_invalid",
                    f"HighState IMU quaternion invalid ({exc}); sport telemetry not live",
                ) from exc

        try:
            rpy = imu["rpy_rad"]
            x = float(pos[0])
            y = float(pos[1])
            vx = float(vel[0])
            vy = float(vel[1])
            roll, pitch, raw_yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
            yaw_rate = float(yaw_rate_raw)
            if not all(math.isfinite(v) for v in (x, y, vx, vy, roll, pitch, raw_yaw, yaw_rate)):
                raise ValueError("nonfinite odometry scalar")
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            with self._lock:
                self._reset_locked()
            raise SafetyViolation("feedback_invalid", f"Malformed HighState odometry: {exc}") from exc

        seq = snap.get("recv_seq")
        seq_int = int(seq) if isinstance(seq, int) and not isinstance(seq, bool) else None

        with self._lock:
            if self._last_stamp is not None:
                if stamp < self._last_stamp - 1e-9:
                    self._reset_locked()
                    raise SafetyViolation("feedback_invalid", "Feedback timestamps moved backwards")
                if stamp - self._last_stamp > self._timeout:
                    self._reset_locked()
            is_new_packet = (
                self._last_yaw is None
                or (seq_int is not None and seq_int != self._last_seq)
                or (seq_int is None and (self._last_stamp is None or stamp > self._last_stamp))
            )
            if self._last_yaw is None:
                self._unwrapped = raw_yaw
            elif is_new_packet:
                self._unwrapped += wrap(raw_yaw - self._last_yaw)
            self._last_yaw = raw_yaw
            self._last_stamp = stamp
            self._last_seq = seq_int
            unwrapped = self._unwrapped
            gen = self.odom_generation

        pose = {
            "x": x,
            "y": y,
            "vx": vx,
            "vy": vy,
            "speed": math.hypot(vx, vy),
            "odom_yaw": raw_yaw,
            "yaw": unwrapped,
            "raw_yaw": raw_yaw,
            "roll": roll,
            "pitch": pitch,
            "yaw_rate": yaw_rate,
            "angular_speed": abs(yaw_rate),
            "odom_stamp": stamp,
            "recv_seq": seq_int,
            "odom_generation": gen,
            "mode": snap.get("mode"),
            "mode_name": snap.get("mode_name", "unknown"),
        }
        return pose, snap


class LocoRelativeMovePlugin:
    """Go1 closed-loop relative displacement and turn card."""

    PREFIX = CARD_LOCO_RELATIVE_MOVE
    TIMEOUT = 300
    MAX_MOTION_SECONDS = 120.0
    HANDOFF_TIMEOUT = 4.0
    STOP_CONFIRM_TIMEOUT_S = 3.0
    CONTROL_PERIOD_S = 0.05  # 20 Hz closed-loop control, well inside 0.5 s SDK move watchdog

    #Safety reasons caused by goal convergence/progress limits rather than hardware/telemetry fault.
    # Goal residuals still fail the action, but do not block a new target after confirmed standstill.
    _NON_LATCHING_REASONS = frozenset({"position_residual", "heading_residual", "lateral_residual"})

    def __init__(
        self,
        plugin_config: dict | None,
        namespace: str,
        executor,
        client,
        *,
        notify=acp_notify,
        clock=time.monotonic,
        peer_plugins: list | None = None,
    ):
        del namespace, executor
        cfg = dict(plugin_config or {})
        self._client = client
        self._notify = notify
        self._clock = clock
        self._peers: list = list(peer_plugins or [])
        self._peer_entries: list[tuple[object, str]] = []
        for peer in self._peers:
            peer_name, peer_actions = _tool_names_and_actions(peer)
            checker = getattr(peer, "is_busy", None)
            if not callable(checker) or not _accepts_snapshot(checker):
                raise TypeError(
                    f"Base peer {peer_name!r} must implement is_busy(snapshot=None) "
                    "for driver-local base arbitration (see unitree/go1/CONTRIBUTING.md)"
                )
            if "stop" in peer_actions and not callable(getattr(peer, "stop_for_handoff", None)):
                raise TypeError(
                    f"Stoppable base peer {peer_name!r} must implement stop_for_handoff() "
                    "for driver-local base arbitration (see unitree/go1/CONTRIBUTING.md)"
                )
            self._peer_entries.append((peer, peer_name))

        self.speed = float(cfg.get("translation_speed", 0.30))
        self.yaw_speed = float(cfg.get("rotation_speed", 0.50))
        self.min_speed = float(cfg.get("min_translation_speed", 0.18))
        self.min_yaw_speed = float(cfg.get("min_rotation_speed", 0.25))
        self.min_distance = float(cfg.get("min_distance_m", 0.15))
        self.max_distance = float(cfg.get("max_distance_m", 5.0))
        self.min_angle_deg = float(cfg.get("min_angle_deg", 10.0))
        self.max_angle_deg = float(cfg.get("max_angle_deg", 180.0))
        self.position_tolerance = float(
            cfg.get("position_tolerance_m", RelativeController.POSITION_TOLERANCE)
        )
        self.angle_tolerance_deg = float(
            cfg.get("angle_tolerance_deg", math.degrees(RelativeController.ANGLE_TOLERANCE))
        )
        self.settle_seconds = float(
            cfg.get("settle_seconds", RelativeController.SETTLE_SECONDS)
        )
        self.stall_seconds = float(
            cfg.get("stall_seconds", RelativeController.STALL_SECONDS)
        )
        self.allow_lateral = bool(cfg.get("allow_lateral", True))
        self.diagnostics_dir = Path(cfg.get("diagnostics_dir", "/tmp/go1-relative-motion"))

        if not (math.isfinite(self.speed) and 0 < self.speed <= 1.0
                and math.isfinite(self.yaw_speed) and 0 < self.yaw_speed <= 2.0):
            raise ValueError("speeds must be finite: translation in (0, 1.0], rotation in (0, 2.0]")
        if not math.isfinite(self.min_speed) or not 0 < self.min_speed <= self.speed:
            raise ValueError("min_translation_speed must be in (0, translation_speed]")
        if not math.isfinite(self.min_yaw_speed) or not 0 < self.min_yaw_speed <= self.yaw_speed:
            raise ValueError("min_rotation_speed must be in (0, rotation_speed]")
        if not (math.isfinite(self.position_tolerance) and self.position_tolerance > 0):
            raise ValueError("position_tolerance_m must be positive")
        if not (math.isfinite(self.min_distance)
                and self.position_tolerance < self.min_distance <= self.max_distance <= 10.0):
            raise ValueError("min_distance_m must exceed position_tolerance_m and be <= max_distance_m")
        if not (math.isfinite(self.angle_tolerance_deg) and self.angle_tolerance_deg > 0):
            raise ValueError("angle_tolerance_deg must be positive")
        if not (math.isfinite(self.min_angle_deg)
                and self.angle_tolerance_deg < self.min_angle_deg <= self.max_angle_deg <= 180.0):
            raise ValueError("min_angle_deg must exceed angle_tolerance_deg and be <= max_angle_deg <= 180")

        self.safety_config = dict(cfg.get("safety") or {})
        MotionSafety(self.speed, self.yaw_speed, self.safety_config)
        self._feedback_timeout = float(
            self.safety_config.get("feedback_timeout_s",
                                   MotionSafety.DEFAULTS["feedback_timeout_s"])
        )
        self._tracker = Go1PoseTracker(
            self._client,
            clock=self._clock,
            timeout=self._feedback_timeout,
        )

        self.command_lock = threading.RLock()
        self.handoff_lock = threading.RLock()
        self._epoch_lock = threading.Lock()
        self._stop_epoch = 0
        self._last_emergency_epoch = 0
        self._arbitrator = BasePeerArbitrator(self.handoff_lock, self.command_lock)
        self._completion_gate = CompletionGate()
        self.active: dict | None = None
        self.faulted = False
        self.closed = False
        self.last_result: dict | None = None

    def _bump_stop_epoch(self, *, emergency: bool = False) -> int:
        with self._epoch_lock:
            self._stop_epoch += 1
            if emergency:
                self._last_emergency_epoch = self._stop_epoch
            return self._stop_epoch

    def _current_stop_epoch(self) -> int:
        with self._epoch_lock:
            return self._stop_epoch

    def response_sent(self, action_id: str) -> None:
        """Release a terminal ACP callback after the MCP caller receives action_id."""
        self._completion_gate.release(action_id)

    @property
    def busy(self) -> bool:
        return self.active is not None

    def is_busy(self, snapshot: dict | None = None) -> bool:
        """Implement the uniform `x-resource: base` peer contract."""
        del snapshot
        return self.busy or self.faulted

    def _busy_peer_info(self, snapshot: dict | None = None) -> tuple[str, str]:
        for peer, peer_name in self._peer_entries:
            try:
                if bool(peer.is_busy(snapshot=snapshot)):
                    reason_fn = getattr(peer, "busy_reason", None)
                    reason = str(reason_fn() or "").strip() if callable(reason_fn) else ""
                    return peer_name, reason
            except Exception as exc:  # noqa: BLE001
                return peer_name, f"is_busy check failed: {exc}"
        return "", ""

    def get_tool(self) -> dict:
        props: dict = {
            "action": {
                "type": "string",
                "enum": ["move", "stop_move", "info"],
                "description": "Action to perform",
            },
            "x": {
                "type": "number",
                "title": "X 前后距离 (m)",
                "default": 0,
                "minimum": -self.max_distance,
                "maximum": self.max_distance,
                "description": (
                    f"起始机身坐标系前后相对距离（米，+前进 / -后退）。0 表示不前后移动；"
                    f"非 0 时绝对值须在 [{self.min_distance}, {self.max_distance}] 米之间。"
                ),
            },
            "y": {
                "type": "number",
                "title": "Y 横移距离 (m)",
                "default": 0,
                "minimum": -self.max_distance if self.allow_lateral else 0,
                "maximum": self.max_distance if self.allow_lateral else 0,
                "description": (
                    (
                        f"起始机身坐标系左右相对位移（米，+左移 / -右移）。0 表示不横移；"
                        f"非 0 时绝对值须在 [{self.min_distance}, {self.max_distance}] 米之间。"
                    )
                    if self.allow_lateral
                    else "当前配置已禁用横移（allow_lateral=false），仅允许传 0。"
                ),
            },
            "angle": {
                "type": "number",
                "title": "转向角度 (°)",
                "default": 0,
                "minimum": -self.max_angle_deg,
                "maximum": self.max_angle_deg,
                "description": (
                    f"相对起始朝向的目标转角（度）。0 表示保持原朝向；非 0 时绝对值须在 "
                    f"[{self.min_angle_deg:.0f}, {self.max_angle_deg:.0f}] 度之间。"
                    "正值配合 direction(left/right) 指定左/右转；也可不传 direction 直接用正负号（+左转 / -右转）。"
                ),
            },
            "direction": {
                "type": "string",
                "title": "转向方向",
                "enum": ["left", "right"],
                "description": (
                    "可选：当 angle > 0 时指定转向方向（left 为左转 +vyaw，right 为右转 -vyaw，省略时默认 left）；"
                    "若直接用负角度表示右转请勿同时传 direction。"
                ),
            },
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Go1 闭环相对位移与精确转向（HIGHLEVEL，闭环期间固定使用 trot 步态）。以接到指令时的机身位置和朝向为基准，"
                f"支持按米前进/后退/横移与按角度原地转向，基于 HighState 位置与 IMU 航向实时闭环修正，"
                f"到位（±{self.position_tolerance * 100:.0f}cm / ±{self.angle_tolerance_deg:.0f}°）"
                "且确认停稳后通过 ACP 返回结果；支持 stop_move 主动取消及反馈超时/倾角/跳变自动保护停机。"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": props,
                "x-action-params": {
                    "move": {
                        "params": ["x", "y", "angle", "direction"],
                        "description": (
                            "执行相对位移与转向：先平移到位并停稳，再原地转向到目标朝向（纯转向直接原地转），"
                            "单次最长执行 120 秒。"
                        ),
                    },
                    "stop_move": {
                        "params": [],
                        "description": "立即取消当前相对移动并确认停稳。",
                    },
                    "info": {
                        "params": [],
                        "description": "查看卡片状态、反馈新鲜度、配置参数与最近一次执行结果。",
                    },
                },
                "x-resource": "base",
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop_move"},
                    "on_interrupt_all": {"action": "stop_move"},
                },
                "x-completion": {"actions": ["move"], "timeout": self.TIMEOUT},
            },
        }

    def plan(self, args: dict) -> dict:
        raw_x = args.get("x", 0)
        raw_y = args.get("y", 0)
        raw_angle = args.get("angle", 0)
        raw_direction = args.get("direction")
        explicit_dir = raw_direction is not None
        direction = "left" if raw_direction is None else raw_direction

        for label, raw in (("x", raw_x), ("y", raw_y), ("angle", raw_angle)):
            if isinstance(raw, bool):
                raise ValueError(f"{label} must be a finite number")

        try:
            x = float(0 if raw_x is None else raw_x)
            y = float(0 if raw_y is None else raw_y)
            angle = float(0 if raw_angle is None else raw_angle)
        except (TypeError, ValueError, OverflowError):
            raise ValueError("x, y, and angle must be finite numbers") from None

        if not all(math.isfinite(v) for v in (x, y, angle)):
            raise ValueError("x, y, and angle must be finite")

        if y != 0.0 and not self.allow_lateral:
            raise ValueError("Lateral displacement y is disabled in current configuration")

        for axis, dist in (("x", x), ("y", y)):
            if dist != 0.0 and not (self.min_distance <= abs(dist) <= self.max_distance):
                raise ValueError(
                    f"{axis} must be 0 or have absolute value between "
                    f"{self.min_distance} and {self.max_distance} m"
                )

        if direction not in ("left", "right"):
            raise ValueError("direction must be 'left' or 'right'")

        if angle < 0.0 and explicit_dir:
            raise ValueError(
                f"Ambiguous negative angle ({angle:g}) with explicit direction={direction!r}; "
                "pass a non-negative angle with direction='left'/'right', or omit direction"
            )

        if angle != 0.0 and not (self.min_angle_deg <= abs(angle) <= self.max_angle_deg):
            raise ValueError(
                f"angle must be 0 or have absolute value between "
                f"{self.min_angle_deg:g} and {self.max_angle_deg:g} degrees"
            )

        if angle == 0.0:
            yaw_rad = 0.0
        elif angle < 0.0:
            yaw_rad = math.radians(angle)
        else:
            yaw_rad = math.radians(angle) * (1.0 if direction == "left" else -1.0)

        return {
            "x": x,
            "y": y,
            "yaw": yaw_rad,
            "yaw_deg": round(math.degrees(yaw_rad), 3),
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self.handoff_lock:
            self._shutdown()

    def shutdown(self) -> None:
        self.stop()

    def _shutdown(self) -> None:
        self.closed = True
        job = self.active
        if job is not None:
            self._completion_gate.release(job["id"])
        if job is not None or self.faulted:
            self._cancel_and_stop()
        if job is not None:
            worker = job.get("worker")
            if worker is not None and worker is not threading.current_thread():
                worker.join(timeout=8.0)

    def dispatch(self, action: str, args: dict | None) -> dict | None:
        if action == "info":
            return self._info()
        if action == "move":
            return self._dispatch_move(dict(args or {}))
        with self.handoff_lock:
            return self._dispatch(action, dict(args or {}))

    def _dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action in ("stop", "stop_move"):
            self._bump_stop_epoch()
            peer_stop_acknowledged_at = None
            if not self.busy:
                for peer, peer_name in self._peer_entries:
                    # Pass a non-fresh snapshot sentinel so emergency stop never blocks on
                    # a snapshot RPC before halting a busy or posture-transitioning peer.
                    if bool(peer.is_busy(snapshot={"fresh": False})):
                        stop_peer = getattr(peer, "stop_for_handoff", None)
                        if not callable(stop_peer):
                            with self.command_lock:
                                self.faulted = True
                            msg = f"Busy base peer '{peer_name}' does not implement stop_for_handoff()"
                            if action == "stop":
                                return {"state": "idle", "stop_confirmed_by_feedback": False,
                                        "error": msg}
                            return {"ok": False, "code": "STOP_UNCONFIRMED", "error": msg,
                                    "message": msg, "card": self.PREFIX, "owner": peer_name,
                                    "ret": None, "state": "stop_failed",
                                    "stop_confirmed_by_feedback": False}
                        reply = stop_peer()
                        if not isinstance(reply, dict) or reply.get("ok") is not True:
                            with self.command_lock:
                                self.faulted = True
                            err_payload = dict(reply) if isinstance(reply, dict) else {"error": str(reply)}
                            if action == "stop":
                                return {"state": "idle", "stop_confirmed_by_feedback": False,
                                        "error": err_payload.get("error") or str(reply)}
                            err_payload.setdefault("ok", False)
                            return {**err_payload,
                                    "card": self.PREFIX, "owner": peer_name,
                                    "ret": None, "state": "stop_failed",
                                    "stop_confirmed_by_feedback": False}
                        peer_stop_acknowledged_at = self._clock()
            stop_result = self._cancel_and_stop(
                peer_stop_acknowledged_at=peer_stop_acknowledged_at
            )
            if action == "stop":
                # Lifecycle state stays "idle", while surfacing physical stop confirmation
                # so callers can see an unconfirmed stop without a follow-up `info` poll.
                out = {
                    "state": "idle",
                    "stop_confirmed_by_feedback": bool(
                        stop_result.get("stop_confirmed_by_feedback")
                    ),
                }
                if stop_result.get("error"):
                    out["error"] = stop_result["error"]
                return out
            return stop_result
        return None

    def _dispatch_move(self, args: dict) -> dict:
        try:
            target = self.plan(args)
        except (ValueError, TypeError, OverflowError) as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "error": str(exc), "message": str(exc)}

        # Fast local state checks outside handoff_lock and without any blocking SDK RPC.
        with self.command_lock:
            if self.closed:
                return {"ok": False, "code": "SHUT_DOWN",
                        "error": "loco_relative_move is shut down",
                        "message": "loco_relative_move is shut down"}
            if self.faulted:
                msg = "Previous stop or safety check was not cleared; call stop_move first"
                return {"ok": False, "code": "FAULT_LATCHED", "error": msg, "message": msg}
            if self.busy:
                msg = "loco_relative_move is already running"
                return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}
            in_flight = self._arbitrator.in_flight_owner()
            if in_flight:
                msg = f"Base is busy ({in_flight} is running); stop it first"
                return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg,
                        "owner": in_flight}
            if target["x"] == 0.0 and target["y"] == 0.0 and target["yaw"] == 0.0:
                return {"ok": True, "ret": 0, "card": self.PREFIX,
                        "state": "idle", "noop": True}
            move_stop_epoch = self._current_stop_epoch()

        # Fetch one SDK snapshot outside BOTH handoff_lock and command_lock so an
        # emergency damp/stand_down or stop_move never queues behind a 2 s SdkProxy
        # snapshot RPC. Reuse the snapshot inside handoff_lock for peer checks and
        # pose/admission checks (zero SDK RPCs under handoff_lock).
        snap_error: Exception | None = None
        snap: dict = {"fresh": False}
        if self._client is not None:
            try:
                raw_snap = self._client.snapshot()
                snap = raw_snap if isinstance(raw_snap, dict) else {"fresh": False}
            except Exception as exc:  # noqa: BLE001
                snap_error = exc

        with self.handoff_lock:
            if self._current_stop_epoch() != move_stop_epoch:
                msg = "Move admission was preempted by a concurrent stop or emergency action"
                return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}

            busy_peer, busy_reason = self._busy_peer_info(snapshot=snap)
            if busy_peer:
                detail = f"{busy_peer}: {busy_reason}" if busy_reason else f"{busy_peer} is running"
                msg = f"Base is busy ({detail}); stop it first"
                out = {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg,
                       "owner": busy_peer}
                if busy_reason:
                    out["peer_reason"] = busy_reason
                return out

            try:
                if snap_error is not None:
                    raise snap_error
                initial, snap = self._tracker.read_pose(snap=snap)
                admission = self._check_admission(snap)
                safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                safety.check(initial, self._clock())
            except SafetyViolation as exc:
                return {
                    "ok": False,
                    "code": "PRECONDITION_FAILED",
                    "error": str(exc),
                    "message": str(exc),
                    "safety_reason": exc.reason,
                    **exc.details,
                }
            except Exception as exc:  # noqa: BLE001
                return {"ok": False, "code": "INTERNAL_ERROR",
                        "error": str(exc), "message": str(exc)}

            with self.command_lock:
                if self.closed:
                    return {"ok": False, "code": "SHUT_DOWN",
                            "error": "loco_relative_move is shut down",
                            "message": "loco_relative_move is shut down"}
                if self.faulted:
                    msg = "Previous stop or safety check was not cleared; call stop_move first"
                    return {"ok": False, "code": "FAULT_LATCHED", "error": msg, "message": msg}
                if self.busy:
                    msg = "loco_relative_move is already running"
                    return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}
                in_flight = self._arbitrator.in_flight_owner()
                if in_flight:
                    msg = f"Base is busy ({in_flight} is running); stop it first"
                    return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg,
                            "owner": in_flight}
                if self._current_stop_epoch() != move_stop_epoch:
                    msg = "Move admission was preempted by a concurrent stop or emergency action"
                    return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}

                now = self._clock()
                action_id = f"go1_rel_{uuid4().hex[:8]}"
                self._completion_gate.open(action_id)
                job = {
                    "id": action_id,
                    "cancel": threading.Event(),
                    "preempted_by_emergency": threading.Event(),
                    "motion_done": threading.Event(),
                    "stop_confirmed": False,
                    "deadline": now + self.MAX_MOTION_SECONDS,
                    "initial": initial,
                    "safety": safety,
                    "admission": admission,
                }
                self.active = job
                try:
                    worker = threading.Thread(
                        target=self._run,
                        args=(job, target),
                        daemon=True,
                        name=f"go1_rel_{job['id']}",
                    )
                    job["worker"] = worker
                    worker.start()
                except Exception:
                    self.active = None
                    self._completion_gate.close(action_id)
                    raise

        return {
            "ok": True,
            "ret": 0,
            "card": self.PREFIX,
            "state": "moving",
            "action_id": job["id"],
            "target": target,
            "control": "closed_loop",
        }

    def peer_base_guard(self, tool_name: str, action: str, args: dict | None = None):
        """Arbitrate a sibling `x-resource: base` call via `BasePeerArbitrator`.

        `Go1Bundle.dispatch()` remains the sole caller of every card's `dispatch()`
        for MCP traffic (peer-to-peer stop handoff uses the declared
        `peer.stop_for_handoff()` contract). Policy:
        - Emergency posture-drop actions (`damp`, `stand_down`) preempt an active
          `loco_relative_move` job only (not sibling `gesture`/`special_motion`
          peers), skipping the 3-4 s `_confirm_stop()` standstill wait and bounding
          `command_lock`/`_dispatch_lock` waits to 0.2 s (still bounded by
          `SdkProxy`'s single IPC lock, up to 2 s worst-case if a `snapshot()` RPC
          is stalled), latching `faulted` so the worker never issues a trailing
          `stop_move()` that would overwrite the emergency posture.
        - Ordinary peer stop/interrupt actions (`stop`, `stop_move`,
          `interrupt_motion`, `interrupt_all`) run `_cancel_and_stop()` first to
          confirm standstill before handing off.
        - Non-stopping peer motion actions are blocked with `BASE_BUSY` until idle,
          while `start`/`info` pass through.
        """
        del args
        emergency_immediate = action in ("damp", "stand_down")
        stopping = emergency_immediate or action in (
            "stop", "stop_move", "interrupt_motion", "interrupt_all",
        )

        def _blocked():
            msg = (f"loco_relative_move is {'running' if self.busy else 'fault-latched'}; "
                   f"call stop_move before '{tool_name}.{action}'")
            return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}

        if stopping:
            # An idle card skips the cancellation callback, but a stop may
            # still be awaiting feedback while the emergency posture is sent.
            self._bump_stop_epoch(emergency=emergency_immediate)

        return self._arbitrator.guard(
            tool_name,
            stopping=stopping,
            immediate=emergency_immediate,
            passthrough=action in ("start", "info"),
            is_busy_or_faulted=lambda: self.busy or self.faulted,
            cancel_and_stop=(
                self._cancel_immediate_for_emergency
                if emergency_immediate
                else self._cancel_and_stop
            ),
            make_blocked_error=_blocked,
        )

    def _cancel_immediate_for_emergency(self) -> dict:
        """Preempt active closed-loop motion immediately for `damp` / `stand_down`.

        Sets `preempted_by_emergency` and `cancel`, then makes a bounded attempt
        (<= 0.2 s) to acquire `command_lock` so a stalled SDK RPC inside the 20 Hz
        worker tick cannot delay `damp`/`stand_down` for seconds. Even on timeout,
        `preempted_by_emergency` and `cancel` ensure the worker skips trailing
        velocity/stop commands and latches `faulted=True`.
        """
        self._bump_stop_epoch(emergency=True)
        active_job = self.active
        if active_job is not None:
            active_job["preempted_by_emergency"].set()
            active_job["cancel"].set()
        acquired = self.command_lock.acquire(timeout=0.2)
        try:
            if acquired:
                job = self.active
                if job is not None:
                    job["preempted_by_emergency"].set()
                    job["cancel"].set()
            self.faulted = True
        finally:
            if acquired:
                self.command_lock.release()
        return {
            "ret": 0,
            "state": "emergency_preempted",
            "stop_acknowledged": True,
            "error": None,
        }

    def _check_admission(self, snap: dict) -> dict:
        mode = snap.get("mode")
        mode_name = snap.get("mode_name", "unknown")
        admitted = isinstance(mode, int) and not isinstance(mode, bool) and mode in ADMITTED_MODES
        state = {"admitted": admitted, "mode": mode, "mode_name": mode_name}
        if not admitted:
            raise SafetyViolation(
                "locomotion_not_ready",
                f"Go1 mode {mode} ({mode_name}) cannot execute relative move; stand up first",
                {"locomotion_admission": state},
            )
        return state

    def _info(self) -> dict:
        # Read SDK snapshot outside handoff_lock and command_lock so status polls cannot stall control.
        try:
            raw_snap = self._client.snapshot() if self._client is not None else {"fresh": False}
            snap = raw_snap if isinstance(raw_snap, dict) else {"fresh": False}
        except Exception:  # noqa: BLE001
            snap = {"fresh": False}
        now = self._clock()
        mode = snap.get("mode") if isinstance(snap, dict) else None
        mode_name = snap.get("mode_name", "unknown") if isinstance(snap, dict) else "unknown"
        age = snap.get("telemetry_age_sec") if isinstance(snap, dict) else None
        stamp = snap.get("received_monotonic_s") if isinstance(snap, dict) else None
        if (isinstance(snap, dict) and snap.get("fresh") is True
                and isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                and math.isfinite(float(stamp)) and float(stamp) > 0.0):
            age_val = now - float(stamp)
            fresh = -1e-6 <= age_val <= self._feedback_timeout
            age = round(max(0.0, age_val), 3)
        else:
            fresh = bool(
                isinstance(snap, dict) and snap.get("fresh") is True
                and isinstance(age, (int, float)) and not isinstance(age, bool)
                and 0.0 <= float(age) <= self._feedback_timeout
            )

        with self.command_lock:
            busy = self.busy
            faulted = self.faulted
            state = ("moving" if busy else
                     "stop_failed" if faulted else "idle")
            active_id = self.active["id"] if self.active else None
            last = dict(self.last_result) if self.last_result else None

        return {
            "ok": True,
            "card": self.PREFIX,
            "action": "info",
            "state": state,
            "busy": busy,
            "faulted": faulted,
            "active_action_id": active_id,
            "feedback": {
                "fresh": fresh,
                "mode": mode,
                "mode_name": mode_name,
                "telemetry_age_sec": age,
                "admitted": bool(
                    fresh and isinstance(mode, int) and not isinstance(mode, bool)
                    and mode in ADMITTED_MODES
                ),
            },
            "settings": {
                "translation_speed_m_s": self.speed,
                "min_translation_speed_m_s": self.min_speed,
                "rotation_speed_rad_s": self.yaw_speed,
                "min_rotation_speed_rad_s": self.min_yaw_speed,
                "position_tolerance_m": self.position_tolerance,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "min_distance_m": self.min_distance,
                "max_distance_m": self.max_distance,
                "allow_lateral": self.allow_lateral,
            },
            "last_result": last,
            "timestamp_ms": int(time.time() * 1000),
        }

    def _cancel_and_stop(self, *, peer_stop_acknowledged_at: float | None = None) -> dict:
        stop_epoch = self._bump_stop_epoch()
        # Signal cancellation immediately without waiting for an in-flight RPC holding command_lock.
        active_job = self.active
        if active_job is not None:
            active_job["cancel"].set()
        with self.command_lock:
            job = self.active
            if job is not None:
                job["cancel"].set()
            if job is None and peer_stop_acknowledged_at is not None:
                result = {"ret": 0, "stop_acknowledged": True, "error": None}
                acknowledged_at = peer_stop_acknowledged_at
            else:
                result = self._send_stop()
                acknowledged_at = self._clock()
            if job is None:
                # Standstill confirmation clears the fault latch regardless of body
                # attitude so a tilted/fallen robot can still run loco.recovery_stand
                # or loco.stand_up; tilt remains enforced on move admission and loop ticks.
                stopped = result["ret"] == 0 and self._confirm_stop(
                    acknowledged_at=acknowledged_at,
                )
                # Ordinary overlapping stops invalidate move admission only. A newer
                # emergency invalidates this confirmation and owns the fault latch.
                with self._epoch_lock:
                    if self._last_emergency_epoch > stop_epoch:
                        stopped = False
                        result["error"] = "Stop confirmation superseded by emergency posture"
                    self.faulted = not stopped
                result.update(
                    ok=stopped,
                    card=self.PREFIX,
                    state="idle" if stopped else "stop_failed",
                    stop_confirmed_by_feedback=stopped,
                )
                if not stopped:
                    err = result.get("error") or (
                        "SDK acknowledged the stop, but fresh HighState did not confirm standstill"
                    )
                    result.update(ret=None, error=err, message=err)
                return result

        # Wait outside command_lock so worker can finish its stop sequence and release active.
        finished = job["motion_done"].wait(self.HANDOFF_TIMEOUT)
        with self.command_lock:
            stopped = bool(finished and job["stop_confirmed"] and not self.faulted)
            if not stopped:
                self.faulted = True
            err = None if stopped else (
                "Cancelled motion did not release the base with a confirmed stop"
            )
            result.update(
                ok=stopped,
                card=self.PREFIX,
                ret=0 if stopped else None,
                state="idle" if stopped else "stop_failed",
                stop_confirmed_by_feedback=bool(finished and job["stop_confirmed"]),
                error=err,
            )
            if err:
                result["message"] = err
        return result

    def _send_command(self, vx: float, vy: float, vyaw: float) -> int:
        job = self.active
        if job is not None and job["preempted_by_emergency"].is_set():
            return -1
        if vx == 0.0 and vy == 0.0 and vyaw == 0.0:
            return 0 if self._send_stop()["ret"] == 0 else -1
        applied = self._client.move(vx, vy, vyaw, gait=_TROT_GAIT)
        if not isinstance(applied, dict) or applied.get("error"):
            return -1
        return 0

    def _send_stop(self) -> dict:
        trace = self.active.get("trace") if self.active else None
        record = trace.add("stop_send", command=[0.0, 0.0, 0.0]) if trace else None
        started = self._clock()
        try:
            res = self._client.stop_move()
            if not isinstance(res, dict) or res.get("stopped") is not True or res.get("error"):
                raise RuntimeError(f"stop_move failed: {res}")
            if record is not None:
                record.update(send_ret=0, send_elapsed_s=self._clock() - started)
            return {
                "ret": 0,
                "state": "stop_pending",
                "stop_acknowledged": True,
                "error": None,
            }
        except Exception as exc:  # noqa: BLE001
            if record is not None:
                record.update(send_error=str(exc), send_elapsed_s=self._clock() - started)
            return {
                "ret": None,
                "state": "stop_failed",
                "stop_acknowledged": False,
                "error": str(exc),
            }

    def _confirm_stop(self, *, acknowledged_at: float | None = None) -> bool:
        if acknowledged_at is None:
            with self.command_lock:
                first_stop = self._send_stop()
                if first_stop["ret"] != 0:
                    retry_stop = self._send_stop()
                    if retry_stop["ret"] != 0:
                        return False
                acknowledged_at = self._clock()
        deadline = self._clock() + self.STOP_CONFIRM_TIMEOUT_S
        stable_since: float | None = None
        while self._clock() < deadline:
            try:
                pose, _ = self._tracker.read_pose()
            except Exception as exc:  # noqa: BLE001
                if self.active and self.active.get("trace"):
                    self.active["trace"].add("stop_feedback_error", error=str(exc))
                stable_since = None
                time.sleep(self.CONTROL_PERIOD_S)
                continue
            if pose["odom_stamp"] <= acknowledged_at:
                time.sleep(self.CONTROL_PERIOD_S)
                continue
            if self.active and self.active.get("trace"):
                self.active["trace"].add(
                    "stop_feedback",
                    pose=dict(pose),
                    stable_since_monotonic_s=stable_since,
                )
            if (pose["speed"] <= RelativeController.STOP_SPEED
                    and pose["angular_speed"] <= RelativeController.STOP_YAW_RATE):
                if stable_since is None:
                    stable_since = pose["odom_stamp"]
                if pose["odom_stamp"] - stable_since >= self.settle_seconds:
                    return True
            else:
                stable_since = None
            time.sleep(self.CONTROL_PERIOD_S)
        return False

    def _save_diagnostics(self, action_id: str, status: str, result: dict) -> dict:
        """Persist full trace locally and keep ACP payload compact (<560 chars)."""
        return save_motion_diagnostics(
            self.diagnostics_dir,
            action_id,
            status,
            result,
            extra_summary={"card": self.PREFIX},
            log_prefix="[loco_relative_move]",
        )

    def _run(self, job: dict, target: dict) -> None:
        status = "error"
        result: dict = {}
        now0 = self._clock()
        controller = RelativeController(
            job["initial"],
            target,
            self.speed,
            self.yaw_speed,
            now0,
            min_speed=self.min_speed,
            min_yaw_speed=self.min_yaw_speed,
            position_tolerance=self.position_tolerance,
            angle_tolerance_rad=math.radians(self.angle_tolerance_deg),
            settle_seconds=self.settle_seconds,
            stall_seconds=self.stall_seconds,
            allow_lateral=self.allow_lateral,
            max_corrections=_DEFAULT_MAX_CORRECTIONS,
        )
        trace = MotionTrace(
            job["initial"],
            target,
            {
                "translation_speed": self.speed,
                "rotation_speed": self.yaw_speed,
                "min_translation_speed": self.min_speed,
                "min_rotation_speed": self.min_yaw_speed,
                "position_tolerance_m": self.position_tolerance,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "safety": dict(job["safety"].config),
            },
        )
        job["trace"] = trace
        trace.add(
            "start",
            absolute_target={"x": controller.x, "y": controller.y, "yaw": controller.yaw},
            locomotion_admission=job["admission"],
        )
        previous_tick = None
        last_velocity = (0.0, 0.0, 0.0)
        try:
            while True:
                if job["cancel"].is_set():
                    break
                # Read SDK snapshot outside command_lock so a stalled 2 s SdkProxy
                # snapshot RPC never blocks stop_move() or peer handoff.
                snap_exc: Exception | None = None
                tick_snap: dict = {"fresh": False}
                if self._client is not None:
                    try:
                        raw_snap = self._client.snapshot()
                        tick_snap = raw_snap if isinstance(raw_snap, dict) else {"fresh": False}
                    except Exception as exc:  # noqa: BLE001
                        snap_exc = exc

                with self.command_lock:
                    if job["cancel"].is_set():
                        break
                    now = self._clock()
                    tick = trace.add(
                        "control",
                        phase=controller.phase,
                        loop_interval_s=None if previous_tick is None else now - previous_tick,
                        previous_command=list(last_velocity),
                    )
                    previous_tick = now
                    if now >= job["deadline"]:
                        raise TimeoutError("Relative movement deadline expired")
                    if snap_exc is not None:
                        raise snap_exc

                    pose, snap = self._tracker.read_pose(snap=tick_snap)
                    tick["locomotion_admission"] = self._check_admission(snap)
                    observed = self._clock()
                    tick.update(
                        pose=dict(pose),
                        odom_age_s=observed - pose["odom_stamp"],
                    )
                    controller.update_error(pose)
                    tick["error"] = dict(controller.error)

                    job["safety"].check(pose, observed)
                    velocity, done = controller.step(pose, now)
                    tick.update(
                        command=list(velocity),
                        phase_after_step=controller.phase,
                        error=dict(controller.error),
                        done=done,
                    )
                    if job["cancel"].is_set():
                        break
                    ret = self._send_command(*velocity)
                    tick["send_ret"] = ret
                    last_velocity = velocity
                    if ret != 0:
                        raise RuntimeError(f"Velocity command send failed: {ret}")
                    if done:
                        status = "completed"
                        break
                job["cancel"].wait(self.CONTROL_PERIOD_S)
            if job["cancel"].is_set() and status != "completed":
                status = "cancelled"
        except Exception as exc:  # noqa: BLE001
            trace.add("exception", error=str(exc), exception_type=type(exc).__name__)
            result["error"] = str(exc)
            job["cancel"].set()
            if isinstance(exc, SafetyViolation):
                result["safety_reason"] = exc.reason
                result.update(exc.details)
        finally:
            if job["preempted_by_emergency"].is_set():
                # Emergency peer action (`damp` / `stand_down`) took immediate
                # ownership of the chassis; do NOT issue a trailing `stop_move()`
                # that would overwrite its `set_posture(damp/stand_down)` command.
                stopped = False
                result.setdefault(
                    "error",
                    "Preempted by emergency peer action (damp/stand_down); call stop_move to clear fault",
                )
            elif status != "completed":
                stopped = self._confirm_stop()
                if not stopped:
                    status = "error"
                    result.setdefault("error", "Stop could not be confirmed from fresh HighState feedback")
            else:
                # Controller already observed settle_seconds of fresh advancing zero-speed
                # HighState feedback while commanding (0, 0, 0) / stop_move(), and the
                # final done=True tick's _send_command(0, 0, 0) succeeded.
                stopped = True

            result.update(controller.error)
            result["stop_confirmed_by_feedback"] = stopped
            result["target"] = {
                "x": round(controller.x, 4),
                "y": round(controller.y, 4),
                "yaw_rad": round(controller.yaw, 4),
            }
            trace.add(
                "terminal",
                status=status,
                stop_confirmed_by_feedback=stopped,
                error=result.get("error"),
            )
            if status == "error" or result.get("error"):
                result["motion_trace"] = trace.export(full=True)

            safety_reason = result.get("safety_reason")
            latch_fault = (
                not stopped
                or (safety_reason is not None and safety_reason not in self._NON_LATCHING_REASONS)
            )
            try:
                summary = self._save_diagnostics(job["id"], status, result)
            except Exception as exc:
                print(f"[loco_relative_move] diagnostics failed for {job['id']}: {exc}", flush=True)
                summary = {
                    "card": self.PREFIX,
                    "stop_confirmed_by_feedback": stopped,
                    "diagnostics_error": "Failed to serialize motion diagnostics",
                }
                if result.get("error"):
                    summary["error"] = str(result["error"])[:120]
            with self.command_lock:
                self.faulted = self.faulted or latch_fault
                job["stop_confirmed"] = stopped
                self.last_result = {"action_id": job["id"], "status": status, **summary}
                if self.active is job:
                    self.active = None
                job["motion_done"].set()

            self._completion_gate.wait(job["id"], timeout=5.0)
            self._notify(job["id"], status, summary, tool=self.PREFIX)


def make_loco_relative_move(plugin_config, namespace, executor, client, **kwargs):
    return LocoRelativeMovePlugin(plugin_config, namespace, executor, client, **kwargs)
