"""One bounded J12 plan at a time, with measured completion and stop confirmation."""

import math
import threading
import time
from dataclasses import dataclass
from uuid import uuid4

from control import T800_JOINT_INDEX, action_schema, waist_feedback
from device import _JOINT_PLAN_COMPLETED_PROGRESS_MIN, _t800_acp_notify, _t800_acp_status, _with_lifecycle

INDEX = T800_JOINT_INDEX["J12_TORSO_YAW"]
# Provisional commissioning limits and timing budgets. See README for the
# derivation, offline evidence and measurements still required on T800.
LIMIT_DEG = 30
# A recovery must not travel farther than a normal turn from -30 to +30.
MAX_CENTER_TRAVEL_DEG = 2 * LIMIT_DEG
MAX_MEAN_DEG_S = 10
MAX_AGE_S = 0.2
MAX_TILT_RAD = math.radians(8)
START_LEG_SPEED_RAD_S = 0.2
STILL_RAD_S = 0.03
TOLERANCE_DEG = 1.0
NORMAL_RANGE_DEG = LIMIT_DEG + TOLERANCE_DEG
# Use the G1/Q1 observation window pending T800 qualification. Check both
# the reported speed and its implied maximum displacement over that window.
SETTLE_S = 0.3
STOP_TIMEOUT_S = 3.0
# After stop confirmation, reserve one second for the local Core receipt.
# The remaining shutdown time belongs to the other plugins and ROS.
SHUTDOWN_ACK_WAIT_S = 1.0
ARRIVAL_GRACE_S = 3.0
MCP_REPLY_TIMEOUT_S = 2.0
NO_PROGRESS_S = 1.5
MAX_PROGRESS_STEP_DEG = 0.1
PROGRESS_FRACTION = 0.01


class WaistActionId(str):
    """Only the admission reply is marked. Status and ACP carry plain strings."""

    response_mark = "t800_waist_admitted"


@dataclass
class Move:
    action_id: str
    target: float
    duration: float
    started: float
    remaining: float
    progress_at: float
    progress_step: float
    recovery_side: float = 0
    request_id: int = 0
    replied: bool | None = None
    cancelling: float | None = None
    error: str = ""
    cancel_error: str = ""
    reported: bool = False
    waiting_for: str | None = "planner"
    stable_since: float | None = None
    stable_min: float = 0.0
    stable_max: float = 0.0
    last_sample: float = 0.0
    cancel_sent_at: float | None = None
    cancel_request_id: int | None = None

    def travel_error(self, angle, now):
        if self.recovery_side:
            # Keep the remaining corridor on the original side of zero. A
            # reversal beyond the arrival tolerance or an overshoot must stop.
            offset = self.recovery_side * angle
            if not -TOLERANCE_DEG <= offset <= min(MAX_CENTER_TRAVEL_DEG, self.remaining + TOLERANCE_DEG):
                return "waist moved away from center or overshot zero"
        elif abs(angle) > NORMAL_RANGE_DEG:
            return "waist left normal operating range"
        if self.stalled(angle, now):
            return "no measured progress toward waist target"
        return ""

    def stalled(self, angle, now):
        # Native feedback has no commanded trajectory. Track measured gains
        # toward the target, ignoring small oscillations and in-tolerance holds.
        distance = abs(angle - self.target)
        if distance <= TOLERANCE_DEG or self.remaining - distance >= self.progress_step:
            self.remaining = min(self.remaining, distance)
            self.progress_at = now
        return now - self.progress_at >= NO_PROGRESS_S

    def settled(self, angle, received, now):
        # Both clocks are monotonic. Begin when stillness is first observed.
        # Only distinct frame receipts advance the window.
        if received > self.last_sample:
            self.stable_min = min(self.stable_min, angle)
            self.stable_max = max(self.stable_max, angle)
            if (self.stable_since is None or received - self.last_sample > MAX_AGE_S
                    or self.stable_max - self.stable_min > math.degrees(STILL_RAD_S * SETTLE_S)):
                self.stable_since = now
                self.stable_min = self.stable_max = angle
            self.last_sample = received
        return self.stable_since is not None and self.last_sample - self.stable_since >= SETTLE_S


class WaistPlugin:
    PREFIX = "waist"
    pauses_streams_after_admission = True

    def __init__(self, state, planner, group, config, pause_streams):
        self.state = state
        self.planner = planner
        self.group = group
        self.pause_streams = pause_streams
        self.enabled = config.get("motion_enabled") is True
        self.armed = False
        self.admission_lock = threading.RLock()
        self.active: Move | None = None
        self.last = {}
        self.closed = True
        self.worker = None

    def dependencies_ready(self, plugins):
        return self.state in plugins and self.planner in plugins

    def get_tool(self):
        schema = action_schema(_with_lifecycle({
            "start": ([], "启动本次会话，配置允许时启用腰部控制"),
            "set_angle": (["angle_deg", "duration_s", "confirm"], "按标定中位指定绝对腰角"),
            "center": (["duration_s", "confirm"], f"回到零位，无角度参数，最大回正行程 {MAX_CENTER_TRAVEL_DEG}°"),
            "status": ([], "查询实测角度、模式、当前动作和最近结果"),
            "stop": ([], "停用并取消本卡动作，等待规划器与腰部停稳反馈"),
        }), {
            "angle_deg": {"type": "number", "minimum": -LIMIT_DEG, "maximum": LIMIT_DEG,
                          "description": "绝对偏航角（度），按 J12 正方向"},
            "duration_s": {"type": "number", "minimum": 0.5, "maximum": 10, "default": 1.5,
                           "description": "期望时长（秒），按实际行程限制平均速度并自动延长"},
            "confirm": {"type": "boolean", "description": "确认站稳且周围有足够空间，明确传 true"},
        }, "T800 腰部转动", completion=(["set_angle", "center"], 30))
        schema["allOf"] = [
            {"if": {"properties": {"action": {"const": "set_angle"}}}, "then": {"required": ["angle_deg"]}},
            {"if": {"properties": {"action": {"const": "center"}}}, "then": {"not": {"required": ["angle_deg"]}}},
            {"if": {"properties": {"action": {"enum": ["set_angle", "center"]}}},
             "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}}},
        ]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"},
                             "on_interrupt_all": {"action": "stop"}}
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False, "inputSchema": schema,
                "description": "T800 腰部左右转动、回正与实测读角。动作需下身平衡模式和现场确认。"}

    def start(self):
        with self.admission_lock:
            self.armed = False
            # A previous observer may still be waiting for an ACP response.
            # Resume stop confirmation without depending on that network call.
            if self.closed and self.active:
                self.active.stable_since = None
                self._start_monitor(self.active)
            self.closed = False

    def _start_monitor(self, move):
        worker = threading.Thread(target=self._monitor, args=(move,), daemon=True, name="waist")
        worker.start()
        self.worker = worker

    def stop(self):
        with self.admission_lock:
            self.closed = True
            self.halt()
            worker = self.worker
            action_id = self.active.action_id if self.active else self.last.get("action_id")
            # stop_all() calls halt() first. Credit time already spent stopping.
            remaining = 0.0
            if self.active and self.active.cancelling is not None:
                remaining = max(0.0, self.active.cancelling + STOP_TIMEOUT_S - time.monotonic())
        if worker:
            worker.join(timeout=remaining + SHUTDOWN_ACK_WAIT_S)
            if worker.is_alive():
                print(f"[waist] shutdown wait expired, terminal delivery unconfirmed: action_id={action_id}",
                      flush=True)

    def motion_active(self):
        return self.active is not None

    def _read(self):
        frame, received = self.state.joint_sample()
        age = frame.get("age_sec")
        sample = waist_feedback(frame) if age is not None and age <= MAX_AGE_S else None
        return sample, received, frame

    def _guard(self, sample, frame, motion, *, starting=False):
        if self.closed:
            return "waist plugin closed"
        if not self.enabled:
            return "waist motion disabled"
        if motion.get("stale", True) or motion.get("current_motion_task") != "lower_body_balance":
            return "fresh lower_body_balance required"
        # Never admit on a replay. During motion a transient duplicate cannot
        # extend the lifetime of the previous sample or advance settling.
        if frame["stamp_stalled"] and (starting or sample is None):
            return "J12 source timestamp did not advance"
        if sample is None:
            if frame.get("age_sec") is None or len(frame.get("joints", ())) <= INDEX:
                return "missing J12 waist feedback"
            if frame.get("stale") or frame["age_sec"] > MAX_AGE_S:
                return "stale J12 waist feedback"
            return "invalid J12 angle or velocity"
        stability = self.state.dispatch("stability", {})
        if (stability.get("source_stale", True) or stability.get("state") != "stable"
                or stability["tilt_rad"] > MAX_TILT_RAD
                or not all(math.isfinite(stability[k]) for k in ("roll_rad", "pitch_rad", "angular_speed_rad_s"))):
            return "unstable or missing IMU feedback"
        power = self.state.dispatch("battery", {})
        if power.get("stale", True) or power.get("enabled") is not True or power.get("error_code"):
            return "power unavailable or faulted"
        motor = self.state.dispatch("motor_health", {})
        if motor.get("stale", True):
            return "motor feedback unavailable"
        for key, expected in (("enabled", 1), ("offline", 0), ("error_code", 0)):
            values = motor.get(key, ())
            if len(values) <= INDEX or values[INDEX] != expected:
                return f"invalid J12 motor state: {key}"
        faults = self.state.dispatch("fault_summary", {})
        if faults["state"] != "ok":
            return "motor or power fault"
        return ""

    def _start_error(self, sample, frame, motion, action):
        error = self._guard(sample, frame, motion, starting=True)
        if error:
            return error
        if not self.armed:
            return "call waist.start before moving"
        if abs(sample[1]) > STILL_RAD_S:
            return "waist is moving"
        if any(not abs(j["dq"]) <= START_LEG_SPEED_RAD_S for j in frame["joints"][:INDEX]):
            return "leg feedback unavailable or robot moving"
        if not _t800_acp_status()["configured"]:
            return "ACP transport unavailable"
        offset = abs(math.degrees(sample[0]))
        if offset > MAX_CENTER_TRAVEL_DEG:
            return "waist exceeds maximum center travel"
        if offset > NORMAL_RANGE_DEG and action != "center":
            return "outside normal range, only center is available"
        return ""

    def _ready(self, action):
        sample, _, frame = self._read()
        error = self._start_error(sample, frame, self.state.dispatch("motion_state", {}), action)
        return math.degrees(sample[0]) if sample else None, error

    def dispatch(self, action, args):
        if action == "stop":
            return self.halt()
        if action in ("start", "info", "status"):
            with self.admission_lock:
                if action == "start":
                    if self.active:
                        return {"error": "waist is busy or still stopping"}
                    # Canvas starts every card, including read-only installations.
                    self.armed = self.enabled and not self.closed
                sample, _, frame = self._read()
                motion = self.state.dispatch("motion_state", {})
                move = self.active
                result = {"state": "ready", "angle_deg": math.degrees(sample[0]) if sample else None,
                          "age_s": frame.get("age_sec"), "stamp_stalled": frame["stamp_stalled"],
                          "motion_enabled": self.enabled, "last_result": dict(self.last),
                          "motion": motion.get("current_motion_task"), "armed": self.armed}
                if action == "start":
                    return result
                result["planner_owner"] = self.planner.head_status()["owner"]
                if not move:
                    blockers = self.group.blocking_outputs()
                    result["blocking_outputs"] = blockers
                    if blockers:
                        result["blocked"] = "motion output active"
                    else:
                        result["blocked"] = self.planner.waist_blocker() or self._start_error(sample, frame, motion, action)
                    if sample is None or self.closed:
                        result["state"] = "unavailable"
                else:
                    result.update(state="stopping" if move.cancelling is not None else "running",
                                  action_id=move.action_id, request_id=move.request_id,
                                  target_deg=move.target, blocked=move.error or "waist busy",
                                  cancel_error=move.cancel_error)
                    if move.cancelling is not None:
                        result.update(stop_timed_out=move.reported, waiting_for=move.waiting_for,
                                      cancel_request_id=move.cancel_request_id)
                return result
        if action not in ("set_angle", "center"):
            return {"error": f"unknown waist action: {action}"}
        if action == "center" and "angle_deg" in args:
            return {"error": "center takes no angle_deg, use set_angle for an explicit target"}
        target = 0 if action == "center" else args.get("angle_deg")
        duration = args.get("duration_s", 1.5)
        if args.get("confirm") is not True:
            return {"error": "waist movement requires confirm=true"}
        if type(target) not in (int, float) or not -LIMIT_DEG <= target <= LIMIT_DEG:
            return {"error": f"angle_deg must be within ±{LIMIT_DEG}"}
        if type(duration) not in (int, float) or not 0.5 <= duration <= 10:
            return {"error": "duration_s must be within 0.5..10"}
        with self.admission_lock:
            if self.active:
                return {"error": "waist is busy or still stopping"}
            ticket = self.group.motion_ticket(self.PREFIX)
            before_pause, error = self._ready(action)
            if error:
                return {"error": error}
            busy = self.planner.acquire_waist()
            if busy:
                return busy
            try:
                # The bundle checks for conflicting writers before admission.
                # Only pause a stream for a valid move, then check its release.
                paused = self.pause_streams(self.PREFIX, action)
                result = self._publish_move(action, target, duration, before_pause, ticket)
                if paused and "error" in result:
                    return {**result, "paused_streams": paused}
                return result
            finally:
                if not self.active:
                    self.planner.release_head(self.PREFIX)

    def _publish_move(self, action, target, duration, before_pause, ticket):
        """Recheck admission after releasing streams, while holding the planner lease."""
        blockers = self.group.blocking_outputs(exclude=(self.PREFIX,))
        if blockers:
            return {"error": "motion output active", "blocking_outputs": blockers}
        initial, error = self._ready(action)
        if ticket is None or ticket is not self.group.motion_ticket(self.PREFIX):
            return {"error": "waist request cancelled before publication"}
        if error:
            return {"error": error}
        if abs(initial - before_pause) > TOLERANCE_DEG:
            return {"error": "waist position changed during admission"}
        distance = abs(target - initial)
        duration = max(duration, distance / MAX_MEAN_DEG_S)
        now = time.monotonic()
        # Short, eased turns can travel less than 0.1° in the first
        # observation window. Keep a fixed step for the entire move.
        move = Move(f"t800_waist_{uuid4().hex}", target, duration, started=now,
                    remaining=distance, progress_at=now,
                    progress_step=min(MAX_PROGRESS_STEP_DEG, distance * PROGRESS_FRACTION))
        if abs(initial) > NORMAL_RANGE_DEG:
            move.recovery_side = math.copysign(1, initial)
        # Start the observer before publication. It cannot enter until admission finishes.
        self._start_monitor(move)
        plan = self.planner.plan_waist(math.radians(target), duration)
        if "error" in plan:
            return plan
        move.request_id = plan["request_id"]
        self.active = move
        return {"state": "accepted", "action_id": WaistActionId(move.action_id), "request_id": move.request_id,
                "target_deg": target, "duration_s": duration}

    def response_sent(self, action_id):
        self._handle_reply(action_id, sent=True)

    def response_failed(self, action_id):
        self._handle_reply(action_id, sent=False)

    def _handle_reply(self, action_id, *, sent):
        if not isinstance(action_id, WaistActionId):
            return
        with self.admission_lock:
            move = self.active
            if not move or move.action_id != action_id or move.replied is not None or move.reported:
                return
            move.replied = sent
            if not sent:
                self._cancel(move, "MCP reply failed")
            elif move.cancelling is None and time.monotonic() - move.started > MCP_REPLY_TIMEOUT_S:
                # A late reply can acquire the lock before the next monitor tick.
                self._cancel(move, "MCP reply timeout")

    def halt(self):
        self.group.cancel_pending(self.PREFIX)
        with self.admission_lock:
            self.armed = False
            if not self.active:
                return {"state": "idle"}
            move = self.active
            self._cancel(move)
            result = {"state": "stopping", "request_id": move.request_id,
                      "cancel_request_id": move.cancel_request_id}
            if move.error:
                result["error"] = move.error
            if move.cancel_error:
                result["cancel_error"] = move.cancel_error
            return result

    def _cancel(self, move, error=""):
        self.armed = False
        move.error = move.error or error
        if move.cancelling is None:
            move.cancelling = time.monotonic()
            move.stable_since = None
            move.waiting_for = "planner"
        if move.cancel_sent_at is not None:
            return
        try:
            result = self.planner.cancel_waist(move.request_id)
            move.cancel_error = result.get("error", "")
            if not move.cancel_error:
                move.cancel_request_id = result["request_id"]
                move.cancel_sent_at = time.monotonic()
        except Exception as exc:  # noqa: BLE001 - 保留控制权并允许重试底层发布。
            move.cancel_error = f"cancel failed: {exc}"
        # A retry updates transport status, never the original stop reason.
        if move.cancel_error:
            move.error = move.error or move.cancel_error

    def _observe(self, move) -> tuple[str | None, float | None]:
        """Return the outstanding confirmation and measured angle. None clears the hold."""
        now = time.monotonic()
        timeout_at = move.cancelling + STOP_TIMEOUT_S if move.reported else None
        idle, plan_error, progress = self.planner.waist_progress(
            move.request_id, cancelled_at=move.cancel_sent_at, timeout_at=timeout_at,
        )
        sample, received, frame = self._read()
        angle = math.degrees(sample[0]) if sample else None
        if plan_error:
            self.armed = False
            move.error = move.error or plan_error
            if move.cancelling is None:
                move.cancelling = now
                move.stable_since = None
        elif move.cancelling is None:
            error = self._guard(sample, frame, self.state.dispatch("motion_state", {}))
            if not error:
                error = move.travel_error(angle, now)
            if not error and move.replied is None and now - move.started > MCP_REPLY_TIMEOUT_S:
                error = "MCP reply timeout"
            if not error and now - move.started > move.duration + ARRIVAL_GRACE_S:
                error = "waist target not confirmed"
            if error:
                self._cancel(move, error)

        # Report the first missing piece of evidence from this observation.
        if not idle or not sample:
            move.stable_since = None
            return ("planner" if not idle else "joint_feedback"), angle
        if abs(sample[1]) > STILL_RAD_S or (
                move.cancelling is None and abs(angle - move.target) > TOLERANCE_DEG):
            move.stable_since = None
            return "stillness", angle
        if not move.settled(angle, received, now):
            return "stillness", angle
        if move.replied is None and not move.reported:
            return "mcp_reply", angle
        if move.cancel_sent_at is not None and not move.error:
            # IDLE and stillness also occur when a controller ignores CANCEL
            # and finishes before our stop deadline. Never attest that as a cancel.
            if not 0 <= progress <= 1:
                move.error = "cancellation unconfirmed (invalid planner progress)"
            elif progress >= _JOINT_PLAN_COMPLETED_PROGRESS_MIN:
                move.error = "cancellation unconfirmed (plan completed)"
            elif abs(angle - move.target) <= TOLERANCE_DEG:
                move.error = "cancellation unconfirmed (waist at target)"
        return None, angle

    def _monitor(self, move):
        while True:
            report = None
            with self.admission_lock:
                # On restart, an old ACP call can finish after a new observer
                # took over the same unconfirmed move.
                if self.worker is not threading.current_thread() or self.active is not move:
                    return
                try:
                    move.waiting_for, angle = self._observe(move)
                except Exception as exc:  # noqa: BLE001 - 反馈异常也必须尝试取消并回报 ACP。
                    move.error = move.error or f"feedback failed: {exc}"
                    if move.cancelling is None:
                        self._cancel(move)
                    move.stable_since = None
                    move.waiting_for, angle = "feedback_error", None
                settled = move.waiting_for is None
                now = time.monotonic()
                expired = move.cancelling is not None and now - move.cancelling >= STOP_TIMEOUT_S
                if (settled or expired) and not move.reported:
                    move.reported = True
                    status = "cancelled" if move.cancelling is not None else "completed"
                    if expired:
                        move.error = move.error or "stop unconfirmed"
                    if move.error:
                        status = "error"
                    self.last = {"state": status, "action_id": move.action_id, "request_id": move.request_id,
                                 "cancel_request_id": move.cancel_request_id,
                                 "target_deg": move.target, "angle_deg": angle, "settled": settled,
                                 "error_deg": angle - move.target if angle is not None else None,
                                 "elapsed_s": now - move.started, "error": move.error,
                                 "cancel_error": move.cancel_error}
                    report = dict(self.last)
                if settled:
                    self.active = None
                    self.planner.release_head(self.PREFIX)
            if report:
                if report["state"] != "completed":
                    # Keep raw transport exception details out of container logs.
                    print(
                        f"[waist] action_id={move.action_id} request_id={move.request_id} "
                        f"cancel_request_id={move.cancel_request_id} state={report['state']} settled={settled} "
                        f"angle_deg={angle} waiting_for={move.waiting_for} "
                        f"error={report['error'].partition(':')[0]!r} "
                        f"cancel_error={report['cancel_error'].partition(':')[0]!r}",
                        flush=True,
                    )
                sent = _t800_acp_notify(move.action_id, report["state"], report, self.PREFIX)
                with self.admission_lock:
                    if self.last.get("action_id") == move.action_id:
                        self.last["acp_sent"] = sent
            if settled or (self.closed and expired):
                return
            # After a timeout still sample twice per freshness window to allow recovery.
            time.sleep(MAX_AGE_S / 2 if move.reported else 0.02)
