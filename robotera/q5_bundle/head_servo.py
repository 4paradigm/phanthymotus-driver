"""Continuous Q5 neck velocity control over the Agent Core DDS bus."""

from __future__ import annotations

import copy
import json
import math
import re
import threading
import time

from body_command import get_router
from common.control import ControlSink, Verdict, parse_descriptor
from control_contract import q5_ensure_active
from joint_limits import JOINT_LIMITS, limits_for
from q5_media_bridge import HEAD_ZERO_QUEUE_DEPTH


CARD = "head_servo"
# Navi port 2 is separate from the chassis velocity stream on port 0.
INPUT_FORMAT = "control/head_velocity"
# 0.15 rad/s per 50 ms tick = 3.0 rad/s^2 (matching Tianyi 2.0's angular_acceleration).
# Reaches default max_wz (0.60 rad/s) smoothly in four 20 Hz ticks.
MAX_SPEED_STEP = 0.15  # rad/s per command
# The descriptor requires positive steps even for axes pinned to zero.
PINNED_STEP = 1e-6
JOINTS = ("neck_pitch_joint", "neck_yaw_joint")
TICK_S = 0.05
MAX_INTEGRATION_S = 0.15
# Timing budgets matched to Q5 #010's camera_depth + vop + navi (10 Hz, ttl=200 ms)
# pipeline. Unlike a velocity-coasting wheel base, head_servo integrates position
# targets with hold_on_command_expiry=True (total observation-to-hold age is bounded
# by MAX_OBS_AGE_MS, and silence never coasts past the last integrated target):
# per-command travel is bounded by max_wz * dt <= max_lead_deg (5 deg default,
# 10 deg ceiling), and every target is hard-clamped inside the verified envelope.
# Even under a conservative velocity-coasting upper bound, MAX_WZ_CEILING * WATCHDOG_MS
# = 0.75 * 0.35 = 0.2625 rad (~15.0 deg) stays within the verified half-envelope.
WATCHDOG_MS = 350
MAX_OBS_AGE_MS = 500
# Default/ceiling speed caps grounded in Q5 head_gesture's verified 0.75 rad/s
# average rate. Raising default max_wz from 0.25 to 0.60 lifts navi's
# coordinated chassis yaw cap (0.65 * max_wz) from 0.16 to 0.39 rad/s.
DEFAULT_MAX_WY = 0.40
DEFAULT_MAX_WZ = 0.60
MAX_WY_CEILING = 0.50
MAX_WZ_CEILING = 0.75
MAX_SPEED = (DEFAULT_MAX_WY, DEFAULT_MAX_WZ)
# At 20 Hz and 0.60 rad/s one tick is 1.72 deg; 5.0 deg allows ~3 ticks of
# tracking headroom while preventing overshoot against mechanical resistance.
DEFAULT_MAX_LEAD_DEG = 5.0
MAX_LEAD_DEG_CEILING = 10.0
MAX_LEAD_RAD = math.radians(DEFAULT_MAX_LEAD_DEG)
# Keep targets ~1.72 degrees inside each URDF limit. This is an estimated
# clearance, not a measured stopping distance.
SOFT_MARGIN_RAD = 0.03
# Configurable soft limits (degrees), clamped inside both URDF +/- SOFT_MARGIN_RAD
# and Beijing Q5 #010's verified stall-free yaw envelope (+/-15 deg; widening yaw
# beyond +/-15 deg requires a measured stall/torque sweep first).
VERIFIED_YAW_MIN_DEG = -15.0
VERIFIED_YAW_MAX_DEG = 15.0
DEFAULT_PITCH_MIN_DEG = -13.0
DEFAULT_PITCH_MAX_DEG = 38.0
DEFAULT_YAW_MIN_DEG = VERIFIED_YAW_MIN_DEG
DEFAULT_YAW_MAX_DEG = VERIFIED_YAW_MAX_DEG
CONFIG_LIMITS = {
    "max_wy": MAX_WY_CEILING,
    "max_wz": MAX_WZ_CEILING,
    "max_lead_deg": MAX_LEAD_DEG_CEILING,
}
ANGLE_LIMIT_KEYS = ("pitch_min_deg", "pitch_max_deg", "yaw_min_deg", "yaw_max_deg")
DEFAULT_SETTINGS = {
    "max_wy": DEFAULT_MAX_WY,
    "max_wz": DEFAULT_MAX_WZ,
    "max_lead_deg": DEFAULT_MAX_LEAD_DEG,
    "pitch_min_deg": DEFAULT_PITCH_MIN_DEG,
    "pitch_max_deg": DEFAULT_PITCH_MAX_DEG,
    "yaw_min_deg": DEFAULT_YAW_MIN_DEG,
    "yaw_max_deg": DEFAULT_YAW_MAX_DEG,
}
SETTINGS_KEYS = frozenset(DEFAULT_SETTINGS)
CONFIG_DESCRIPTIONS = {
    "max_wy": "俯仰角速度上限（rad/s，默认 0.40）",
    "max_wz": "偏航角速度上限（rad/s，默认 0.60）",
    "max_lead_deg": "目标位置相对实际位置的最大领先角度（度，默认 5.0）",
    "pitch_min_deg": "俯仰软下限（度，负为抬头），须在 URDF 软限位内",
    "pitch_max_deg": "俯仰软上限（度，正为低头），须在 URDF 软限位内",
    "yaw_min_deg": "偏航软下限（度，负为右转，默认 -15），限于已实测无堵转包络 [-15, 15]",
    "yaw_max_deg": "偏航软上限（度，正为左转，默认 +15），限于已实测无堵转包络 [-15, 15]",
}
# Independent estimates for local feedback freshness. Joint positions
# drive each integration step, while the slower state checks gate motion.
FEEDBACK_AGE_MS = 500
FSM_AGE_MS = 2500
LIFECYCLE_MAX_AGE_S = 2.5
SUBSCRIPTION_TIMEOUT_S = 1.0
# Required silence after an interrupted head stream before a brand-new navi
# session may auto-resume a yielded/paused head_servo (2x watchdog).
AUTO_RESUME_QUIET_S = 1.0
MPC_POLL_S = 0.15
MPC_MAX_AGE_S = 0.4
# vendor/xbot_common_interfaces/msg/FaultStatus.msg defines FATAL=0,
# CRITICAL=1 and ERROR=2 as byte constants, but level is uint8.
FAULT_LEVEL_CRITICAL = 1
FAULT_LEVEL_ERROR = 2
TOPIC_PATTERN = re.compile(r"(?:/[a-zA-Z_][a-zA-Z0-9_]*)+")


def _clamp(value, lower, upper):
    return max(lower, min(value, upper))


class _RobotInterlocks:
    """Read Q5 faults and confirm that the vendor MPC is idle."""

    def __init__(self, executor):
        from rclpy.node import Node
        from xbot_common_interfaces.msg import FaultArray
        from xbot_common_interfaces.srv import StringMessage

        self.executor = executor
        self.node = Node("q5_head_servo")
        self.blocking_fault = None
        try:
            self.node.create_subscription(FaultArray, "/fault_array_agg", self._on_faults, 10)
            self.client = self.node.create_client(StringMessage, "/teleoperation/service")
            self.request = StringMessage.Request()
            self.request.data = json.dumps({"type": "mpc", "message": '{"command":"query"}'})
            executor.add_node(self.node)
        except Exception:
            self.node.destroy_node()
            raise
        self.pending = None
        self.sent_at = self.idle_at = float("-inf")
        self.activate_client = None

    def reset(self):
        if self.pending is not None:
            self.client.remove_pending_request(self.pending)
            self.pending = None
        self.sent_at = self.idle_at = float("-inf")

    def ensure_active(self, client, stop_event=None):
        """Transition Q5 from READY(3) to ACTIVE(4) via /activate_service without moving arms."""
        self.activate_client, err = q5_ensure_active(
            client,
            self.node,
            self.activate_client,
            stop_event,
        )
        if err is not None:
            raise RuntimeError(err.get("message") or "Q5 /activate_service activation failed")

    def prime(self):
        # ROS spins on a separate thread. Require fresh evidence on each start.
        self.reset()
        self.poll(time.monotonic())
        if self.pending is not None:
            ready = threading.Event()
            self.pending.add_done_callback(lambda _: ready.set())
            if not ready.wait(MPC_MAX_AGE_S):
                self.reset()
                raise RuntimeError("Q5 MPC query timed out")
            self.poll(time.monotonic())

    def close(self):
        try:
            self.reset()
        finally:
            try:
                self.executor.remove_node(self.node)
            finally:
                self.node.destroy_node()

    def poll(self, now):
        if self.pending is not None and self.pending.done():
            try:
                response = self.pending.result()
                status = json.loads(response.message)["status"]
                idle = response.result and type(status) is int and status == 0
            except Exception:
                idle = False
            self.idle_at = self.sent_at if idle else float("-inf")
            self.pending = None
        elif self.pending is not None and now - self.sent_at >= MPC_MAX_AGE_S:
            self.client.remove_pending_request(self.pending)
            self.pending = None
            self.idle_at = float("-inf")
        if self.pending is None and now - self.sent_at >= MPC_POLL_S:
            if self.client.service_is_ready():
                self.pending = self.client.call_async(self.request)
                self.sent_at = now
            else:
                self.idle_at = float("-inf")

    def idle(self, now):
        return now - self.idle_at <= MPC_MAX_AGE_S

    def _on_faults(self, message):
        self.blocking_fault = next(
            (f"{fault.joint_name or 'Q5'} fault {fault.fault_code}"
             for fault in message.faults if fault.is_active
             and (fault.level <= FAULT_LEVEL_CRITICAL or
                  (fault.joint_name in JOINTS and fault.level <= FAULT_LEVEL_ERROR))),
            None,
        )


class Plugin:
    def __init__(self, config, namespace, executor, client, router=None, bridge=None):
        self._client = client
        self._executor = executor
        self._router = router if router is not None else get_router(client, executor)
        self._bridge = bridge
        self._dry_run = config.get("dry_run", True)
        self._signs = (config.get("pitch_sign", 1), config.get("yaw_sign", 1))
        if type(self._dry_run) is not bool or any(type(v) is not int or v not in (-1, 1) for v in self._signs):
            raise ValueError("dry_run must be boolean and pitch_sign/yaw_sign must be +1 or -1")
        self._urdf_soft_limits = {}
        for name in JOINTS:
            bounds = JOINT_LIMITS.get(name)
            if not bounds or not all(map(math.isfinite, bounds)) or bounds[1] - bounds[0] <= 2 * SOFT_MARGIN_RAD:
                raise ValueError(f"missing or invalid Q5 URDF limits for {name}")
            lo, hi = bounds[0] + SOFT_MARGIN_RAD, bounds[1] - SOFT_MARGIN_RAD
            if name == "neck_yaw_joint":
                lo = max(lo, math.radians(VERIFIED_YAW_MIN_DEG))
                hi = min(hi, math.radians(VERIFIED_YAW_MAX_DEG))
            self._urdf_soft_limits[name] = (lo, hi)
        self._descriptor = {
            "control_interface": "motus.control/1",
            "mode": "twist",
            "dof": 6,
            "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
            "frame": "neck_pitch_link",
            "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
            "limits": {
                "lower": [0.0] * 4 + [-v for v in MAX_SPEED],
                "upper": [0.0] * 4 + list(MAX_SPEED),
                "min_magnitude": [0.0] * 6,
                "max_delta_per_step": [PINNED_STEP] * 4 + [MAX_SPEED_STEP] * 2,
                "zero_immediate": True,
            },
            "rate": {"expected_hz": 1 / TICK_S, "max_hz": 1 / TICK_S,
                     "watchdog_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBS_AGE_MS},
            "groups": [{"name": "head", "offset": 0, "count": 6, "unit": "rad/s", "resource": "head"}],
            "force_torque": None,
        }
        self._settings, self._soft_limits, self._descriptor, _ = self._candidate(config, DEFAULT_SETTINGS)
        self._interlocks = _RobotInterlocks(executor) if not self._dry_run and executor is not None else None
        self._events = []
        self._awaiting_motion = False
        self._fault = ""
        self._last_twist = (0.0,) * 6
        self._lock = threading.Lock()
        self._shutdown = threading.Event()
        self._worker = None
        self._state = "idle"
        self._ready_event = None
        self._topic = None
        self._session = None
        self._standby_session = None
        self._session_number = 0
        self._subscription = "inactive"
        self._unsubscribe_error = ""
        self._subscription_deadline = 0.0
        self._sink = None
        self._target = None
        self._last_apply = None
        self._moving_axes = (False, False)
        self._needs_hold = False
        self._hold_status = "not_needed"
        self._auto_resume_armed = False
        self._pause_reason = ""
        self._resume_not_before_wall_ms = 0
        self._last_cmd_mono = None
        self._last_blocked_cmd_mono = None
        self._counts = dict(received=0, published=0, dry_run=0, holds=0, malformed=0)
        self._reason = ""
        self._last_verdict = None
        # Register the declared head handover and release callbacks on the
        # shared BodyCommandRouter so explicit neck cards never discover
        # head_servo via mutable client state.
        self._router.register_head_handover(self.handover_to_head_card)
        register_release = getattr(self._router, "register_head_release", None)
        if callable(register_release):
            register_release(self.on_head_owner_released)

    def on_head_owner_released(self, card: str) -> None:
        if card == CARD:
            return
        with self._lock:
            if self._state == "paused" and self._auto_resume_armed:
                self._resume_not_before_wall_ms = max(
                    self._resume_not_before_wall_ms, int(time.time() * 1000)
                )

    def handover_to_head_card(self, card: str) -> bool:
        # README_dev.md: explicit actions pause the stream first. Serialize
        # the transfer with start/resume so no stream can restart in the gap.
        with self._lock:
            if self._shutdown.is_set():
                return False
            if self._state in ("loading", "running"):
                self._deactivate(
                    "paused",
                    keep_subscription=True,
                    auto_resume=True,
                    pause_reason=f"handover:{card}",
                )
            elif self._state == "paused" and self._auto_resume_armed:
                self._resume_not_before_wall_ms = max(
                    self._resume_not_before_wall_ms, int(time.time() * 1000)
                )
            if self._hold_status == "blocked" or self._unsubscribe_error:
                return False
            return self._router.acquire(card)

    def handover_to_head_control(self):
        return self.handover_to_head_card("head_control")

    def _announce(self, event, reason=""):
        entry = {"event": event, "state": self._state, "reason": reason, "ts_ms": int(time.time() * 1000)}
        self._events.append(entry)
        del self._events[:-32]
        try:
            print(f"[head_servo] {event} {reason}", flush=True)
        except OSError:
            pass  # A closed log pipe must not interrupt a hold or lease release.
        notify = getattr(self._client, "on_activity", None)
        if callable(notify):
            try:
                notify(dict(entry))
            except Exception as exc:
                entry["notification_error"] = str(exc)

    def _candidate(self, args, defaults=None):
        settings = (self._settings if defaults is None else defaults).copy()
        for key, ceiling in CONFIG_LIMITS.items():
            value = args.get(key, settings[key])
            if type(value) not in (int, float) or not 0 < value <= ceiling:
                raise ValueError(f"{key} must be a number in (0, {ceiling}]")
            settings[key] = float(value)
        soft_limits = {}
        for axis_key, joint in (("pitch", "neck_pitch_joint"), ("yaw", "neck_yaw_joint")):
            lo_key, hi_key = f"{axis_key}_min_deg", f"{axis_key}_max_deg"
            lo_deg = args.get(lo_key, settings[lo_key])
            hi_deg = args.get(hi_key, settings[hi_key])
            if (type(lo_deg) not in (int, float) or type(hi_deg) not in (int, float)
                    or not math.isfinite(lo_deg) or not math.isfinite(hi_deg)):
                raise ValueError(f"{lo_key}/{hi_key} must be finite numbers")
            lo_deg, hi_deg = float(lo_deg), float(hi_deg)
            if lo_deg >= hi_deg:
                raise ValueError(f"{lo_key} ({lo_deg:g}) must be < {hi_key} ({hi_deg:g})")
            urdf_lo, urdf_hi = self._urdf_soft_limits[joint]
            lo_rad, hi_rad = math.radians(lo_deg), math.radians(hi_deg)
            if lo_rad < urdf_lo - 1e-9 or hi_rad > urdf_hi + 1e-9:
                raise ValueError(
                    f"{axis_key} limits [{lo_deg:g}, {hi_deg:g}] deg exceed Q5 soft URDF "
                    f"bounds [{math.degrees(urdf_lo):.1f}, {math.degrees(urdf_hi):.1f}] deg"
                )
            settings[lo_key] = lo_deg
            settings[hi_key] = hi_deg
            soft_limits[joint] = (_clamp(lo_rad, urdf_lo, urdf_hi), _clamp(hi_rad, urdf_lo, urdf_hi))
        descriptor = copy.deepcopy(self._descriptor)
        speeds = [settings["max_wy"], settings["max_wz"]]
        descriptor["limits"]["lower"][4:] = [-v for v in speeds]
        descriptor["limits"]["upper"][4:] = speeds
        return settings, soft_limits, descriptor, parse_descriptor(descriptor)

    def _configure(self, args):
        if self._shutdown.is_set():
            raise RuntimeError("head_servo is shutting down")
        if self._unsubscribe_error:
            raise RuntimeError("retry stop to clear the previous subscription before configuring")
        unknown = args.keys() - SETTINGS_KEYS - {"instance_id", "dry_run"}
        if unknown:
            raise ValueError(f"unsupported head_servo settings: {sorted(unknown)}")
        dry_run = args.get("dry_run", self._dry_run)
        if type(dry_run) is not bool:
            raise ValueError("dry_run must be boolean")
        switching = dry_run != self._dry_run
        if switching and self._state not in ("idle", "error"):
            raise ValueError("stop head_servo before changing dry_run")
        settings, soft_limits, descriptor, parsed = self._candidate(args)
        if switching:
            if not dry_run and self._interlocks is None:
                if self._executor is None:
                    raise RuntimeError("Q5 interlocks unavailable")
                self._interlocks = _RobotInterlocks(self._executor)
            self._dry_run = dry_run
        if self._sink is not None:
            self._sink.reconfigure(parsed)
            # Keep the slew baseline inside tighter bounds without resetting sequence or TTL.
            upper = descriptor["limits"]["upper"]
            self._last_twist = tuple(_clamp(v, -cap, cap) for v, cap in zip(self._last_twist, upper))
            self._sink.rebase(self._last_twist)
        self._settings, self._soft_limits, self._descriptor = settings, soft_limits, descriptor
        if switching:
            self._announce("dry_run_changed", f"dry_run={dry_run}")

    def get_tool(self):
        pitch_lo_deg = math.ceil((math.degrees(self._urdf_soft_limits["neck_pitch_joint"][0]) - 1e-9) * 10.0) / 10.0
        pitch_hi_deg = math.floor((math.degrees(self._urdf_soft_limits["neck_pitch_joint"][1]) + 1e-9) * 10.0) / 10.0
        yaw_lo_deg = math.ceil((math.degrees(self._urdf_soft_limits["neck_yaw_joint"][0]) - 1e-9) * 10.0) / 10.0
        yaw_hi_deg = math.floor((math.degrees(self._urdf_soft_limits["neck_yaw_joint"][1]) + 1e-9) * 10.0) / 10.0
        fields = {
            "dry_run": {
                "type": "boolean",
                "description": "空跑模式（停止后或启动失败并完成清理后可切换）。开启时不下发关节指令，关闭后启动可驱动实机。",
            },
            **{
                key: {"type": "number", "exclusiveMinimum": 0, "maximum": ceiling,
                      "description": CONFIG_DESCRIPTIONS[key]}
                for key, ceiling in CONFIG_LIMITS.items()
            },
            "pitch_min_deg": {
                "type": "number", "minimum": pitch_lo_deg, "maximum": pitch_hi_deg,
                "description": CONFIG_DESCRIPTIONS["pitch_min_deg"],
            },
            "pitch_max_deg": {
                "type": "number", "minimum": pitch_lo_deg, "maximum": pitch_hi_deg,
                "description": CONFIG_DESCRIPTIONS["pitch_max_deg"],
            },
            "yaw_min_deg": {
                "type": "number", "minimum": yaw_lo_deg, "maximum": yaw_hi_deg,
                "description": CONFIG_DESCRIPTIONS["yaw_min_deg"],
            },
            "yaw_max_deg": {
                "type": "number", "minimum": yaw_lo_deg, "maximum": yaw_hi_deg,
                "description": CONFIG_DESCRIPTIONS["yaw_max_deg"],
            },
        }
        defaults = {**self._settings, "dry_run": self._dry_run}
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": "Q5 连续头部角速度控制，接收 wy（俯仰，下为正）和 wz（偏航，左为正）。",
            "topic_in": [{"format": INPUT_FORMAT,
                          "desc": "motus.control/1 六轴 twist，须携带 Unix 毫秒观测时间戳 obs_stamp_ms"}],
            "configSchema": {"type": "object", "properties": {
                key: {**field, "default": defaults[key]} for key, field in fields.items()
            }},
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    # Keep config parameters in configSchema only so the canvas
                    # card renders a clean pause/resume action box without
                    # leaking pre-start dry_run/limit fields onto the card body.
                    "action": {"type": "string", "enum": ["start", "stop", "pause", "resume", "info"]},
                    "input_topic": {"type": "string", "description": "画布连接的头部角速度话题"},
                    "input_topics": {"type": "array", "items": {"type": "string"},
                                     "minItems": 1, "maxItems": 1},
                },
                "x-resource": ["head"],
                "x-is-dangerous": True,
                "x-action-params": {
                    "pause": {"params": [], "description": "立即保持当前头部姿态、让出控制权并暂停（直到手动 resume）"},
                    "resume": {"params": [], "description": "重新获取头部控制权并恢复订阅"},
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause", "params": {"reason": "interrupt"}},
                    "on_interrupt_all": {"action": "pause", "params": {"reason": "interrupt"}},
                },
            },
        }

    def start(self):
        if self._worker is None:
            self._worker = threading.Thread(target=self._run, name="q5_head_servo", daemon=True)
            self._worker.start()

    def stop(self):
        self._shutdown.set()
        with self._lock:
            self._deactivate("idle")
        if self._worker is not None:
            self._worker.join()
        with self._lock:
            if self._interlocks is not None:
                self._interlocks.close()
                self._interlocks = None

    def dispatch(self, action, args):
        with self._lock:
            try:
                if action == "start":
                    if self._state not in ("idle", "error"):
                        raise ValueError("head_servo already started")
                    unknown = args.keys() - SETTINGS_KEYS - {"instance_id", "input_topic", "input_topics"}
                    if unknown:
                        raise ValueError(f"unsupported start settings: {sorted(unknown)}")
                    topics = args.get("input_topics", [])
                    if not isinstance(topics, list) or len(topics) > 1:
                        raise ValueError("head_servo accepts exactly one input topic")
                    topic = args.get("input_topic") or (topics[0] if topics else None)
                    if not isinstance(topic, str) or TOPIC_PATTERN.fullmatch(topic) is None:
                        raise ValueError("connect head_servo to an absolute input_topic before starting")
                    if topics and topic != topics[0]:
                        raise ValueError("input_topic and input_topics disagree")
                    self._activate(topic, args)
                elif action == "config":
                    self._configure(args)
                elif action == "resume":
                    retry = self._state == "error" and self._ready_event == "resumed"
                    if self._state != "paused" and not retry:
                        raise ValueError("resume requires a paused head_servo")
                    self._activate(self._topic, {}, resume=True)
                elif action == "pause":
                    is_interrupt = isinstance(args, dict) and args.get("reason") == "interrupt"
                    if is_interrupt:
                        if self._state in ("loading", "running"):
                            self._deactivate(
                                "paused",
                                keep_subscription=True,
                                auto_resume=True,
                                pause_reason="interrupt",
                                require_full_quiet=True,
                            )
                        elif self._state == "paused" and self._auto_resume_armed:
                            self._resume_not_before_wall_ms = max(
                                self._resume_not_before_wall_ms, int(time.time() * 1000)
                            )
                            self._last_blocked_cmd_mono = time.monotonic()
                    else:
                        # Manual operator pause explicitly yields head control and
                        # stays paused until a manual resume (never auto-resumes).
                        if self._state in ("loading", "running") or self._standby_session is not None:
                            self._deactivate(
                                "paused",
                                keep_subscription=False,
                                auto_resume=False,
                                pause_reason="manual_pause",
                            )
                        elif self._state == "paused":
                            self._auto_resume_armed = False
                            self._pause_reason = "manual_pause"
                elif action == "stop":
                    self._deactivate("idle")
                elif action != "info":
                    return None
            except (ValueError, RuntimeError, OSError) as exc:
                # Core checks the JSON-RPC error before starting with saved settings.
                if action == "config":
                    raise
                # Agent Core uses state, not ok, to detect a failed project start.
                return {"ok": False, "state": "error", "servo_state": self._state,
                        "error": str(exc), "message": str(exc)}
            # Core reads state, so keep the action result distinct from local lifecycle.
            failed = action in ("pause", "stop", "info") and (
                self._hold_status == "blocked" or bool(self._unsubscribe_error)
            )
            state = "error" if failed and action in ("pause", "stop") else self._state
            if action == "config" and self._state == "error":
                # A successful config does not clear the fault or restart the servo.
                state = "configured"
            reason = "; ".join(filter(None, (self._reason, self._unsubscribe_error)))
            port = {"format": INPUT_FORMAT}
            if self._topic:
                port["topic"] = self._topic
            descriptor = copy.deepcopy(self._descriptor)
            descriptor["dry_run"] = self._dry_run
            return {
                "ok": state != "error" and not failed,
                "error": reason if state == "error" or failed else "",
                "fault_reason": self._fault, "events": copy.deepcopy(self._events),
                "holding_state": "watchdog" if self._sink and self._sink.holding else self._state,
                "state": state, "servo_state": self._state, "dry_run": self._dry_run,
                "auto_resume_armed": self._auto_resume_armed,
                "pause_reason": self._pause_reason,
                "config": {**self._settings, "dry_run": self._dry_run},
                "input_topic": self._topic,
                "topic_in": [port],
                "message": "等待头部控制话题订阅就绪" if self._state == "loading" else reason,
                "activity": dict(self._events[-1]) if self._events else None,
                "control_interface": descriptor,
                "subscription": self._subscription, "hold_status": self._hold_status,
                "joint_limits_rad": limits_for(JOINTS),
                "soft_limits_rad": dict(self._soft_limits),
                "limits_deg": {
                    "pitch": [self._settings["pitch_min_deg"], self._settings["pitch_max_deg"]],
                    "yaw": [self._settings["yaw_min_deg"], self._settings["yaw_max_deg"]],
                    "max_lead": self._settings["max_lead_deg"],
                },
                "actual_rad": self._feedback(),
                "target_rad": dict(self._target) if self._target is not None else None,
                "last_verdict": self._last_verdict, "reason": reason,
                "counts": dict(self._counts),
                "sink": self._sink.stats() if self._sink is not None else None,
            }

    def _activate(self, topic, args, *, resume=False):
        if self._unsubscribe_error:
            raise RuntimeError("retry stop to clear the previous subscription before starting")
        settings, soft_limits, descriptor, parsed = self._candidate(args)
        if self._shutdown.is_set() or self._bridge is None:
            raise RuntimeError("Q5 Domain-42 bridge is unavailable")
        self._session_number += 1
        session = self._session_number
        # Cap sender TTL at the watchdog budget and tolerate up to two
        # ticks of clock skew (estimated) for timestamps ahead of Q5.
        sink = ControlSink(
            parsed, self._apply, on_watchdog=self._watchdog, on_abort=self._watchdog,
            max_ttl_ms=WATCHDOG_MS, future_tolerance_ms=100, min_stamp_ms=int(time.time() * 1000),
            require_observation=True, require_live_lease=True, hold_on_command_expiry=True,
        )
        sink.rebase([0.0] * 6)
        if not self._dry_run:
            if self._interlocks is None:
                raise RuntimeError("Q5 interlocks unavailable")
            self._interlocks.prime()
            self._maybe_activate_from_ready()
            self._check_hardware(time.monotonic())
            if not self._router.acquire(CARD):
                raise RuntimeError("another Q5 card owns the head")
        try:
            if not self._bridge.configure_head_servo(topic, session):
                raise RuntimeError("Q5 Domain-42 bridge is unavailable")
        except Exception as exc:
            if not self._dry_run:
                self._router.release(CARD)
            raise RuntimeError(f"head_servo subscription failed: {exc}") from exc
        self._settings, self._soft_limits, self._descriptor = settings, soft_limits, descriptor
        self._last_twist = (0.0,) * 6
        self._topic, self._session, self._sink = topic, session, sink
        self._standby_session = None
        self._auto_resume_armed = False
        self._pause_reason = ""
        self._resume_not_before_wall_ms = 0
        self._last_cmd_mono = None
        self._last_blocked_cmd_mono = None
        self._subscription = "pending"
        self._subscription_deadline = time.monotonic() + SUBSCRIPTION_TIMEOUT_S
        self._target = self._last_apply = self._last_verdict = None
        self._hold_status = "not_needed"
        self._ready_event = "resumed" if resume else "started"
        self._fault = self._reason = ""
        self._state = "loading"
        self._announce("loading", topic)

    def _deactivate(
        self,
        state,
        *,
        keep_subscription=False,
        auto_resume=False,
        pause_reason="",
        require_full_quiet=False,
    ):
        previous = self._state
        prev_session = self._session
        if previous in ("running", "loading"):
            try:
                self._hold()
            except Exception as exc:
                self._hold_status = "blocked"
                self._reason = "; ".join(filter(None, (self._fault, f"hold blocked: {exc}")))
            finally:
                if not self._dry_run:
                    self._router.release(CARD)
        hold_blocked = self._hold_status == "blocked"
        standby_ok = (
            keep_subscription
            and state == "paused"
            and previous in ("running", "loading")
            and prev_session is not None
            and not hold_blocked
            and not self._unsubscribe_error
        )
        # Retrying cleanup must never publish again after the lease was released.
        retry = bool(self._unsubscribe_error)
        if standby_ok:
            self._standby_session = prev_session
            self._auto_resume_armed = bool(auto_resume)
            self._pause_reason = pause_reason
            self._resume_not_before_wall_ms = int(time.time() * 1000)
            self._last_blocked_cmd_mono = (
                time.monotonic() if require_full_quiet else self._last_cmd_mono
            )
            self._subscription = "standby"
        else:
            had_sub = previous in ("running", "loading") or self._standby_session is not None
            self._standby_session = None
            self._auto_resume_armed = False
            self._pause_reason = pause_reason if state == "paused" else ""
            self._last_blocked_cmd_mono = None
            if had_sub or retry:
                try:
                    if not self._bridge.configure_head_servo(None, None):
                        raise RuntimeError("bridge unavailable")
                    self._unsubscribe_error = ""
                    if retry:
                        self._subscription = "inactive"
                except Exception as exc:
                    self._subscription = "unsubscribe_failed"
                    self._unsubscribe_error = f"bridge unsubscribe failed: {exc}"
        self._state, self._session, self._sink = state, None, None
        self._awaiting_motion = False
        if state != "error" and (previous != state or retry):
            event = "stopped" if state == "idle" else state
            if self._hold_status == "blocked" or self._unsubscribe_error:
                event = "stop_failed" if state == "idle" else "pause_failed"
            self._announce(event, "; ".join(filter(None, (self._reason, self._unsubscribe_error))))
        if state == "idle":
            self._topic = None
            self._last_cmd_mono = None
            self._resume_not_before_wall_ms = 0
        if not standby_ok and self._subscription in ("pending", "ready", "standby"):
            self._subscription = "inactive"
        self._target = self._last_apply = None
        self._moving_axes = (False, False)
        self._needs_hold = False

    def _feedback(self, *, required=False):
        snap = self._client.snapshot()
        age = snap.get("age_ms")
        positions = snap.get("joints") or {}
        problem = None
        if not snap.get("fresh") or type(age) not in (int, float) or not 0 <= age <= FEEDBACK_AGE_MS:
            problem = f"stale Q5 neck feedback (age_ms={age})"
        else:
            for name in JOINTS:
                value = positions.get(name)
                lo, hi = JOINT_LIMITS[name]
                if type(value) not in (int, float) or not math.isfinite(value):
                    problem = f"missing or invalid feedback for {name}"
                    break
                if not lo <= value <= hi:
                    problem = f"{name} feedback {value} rad outside [{lo}, {hi}]"
                    break
        if problem:
            if required:
                raise RuntimeError(problem)
            return None
        return {name: positions[name] for name in JOINTS}

    def _maybe_activate_from_ready(self):
        """Auto-transition Q5 from fresh READY(3) to ACTIVE(4) on start/resume.

        Follows head_gesture / leg_control (control_contract.q5_ensure_active):
        calls /activate_service without moving the arms, only after every other
        pre-activation safety gate (MPC idle, no faults, active motion_manager,
        verified body publisher graph, and free head lease) passes. Never runs
        during dry_run or mid-stream polling.
        """
        state = self._client.sensor_snapshot("robot_status") or {}
        age = state.get("age_ms")
        if (state.get("state") != 3 or not state.get("fresh")
                or age is None or not 0 <= age <= FSM_AGE_MS):
            return
        ensure_active = getattr(self._interlocks, "ensure_active", None)
        if not callable(ensure_active):
            return
        now = time.monotonic()
        if not self._interlocks.idle(now):
            raise RuntimeError("Q5 MPC idle state has not been confirmed")
        if self._interlocks.blocking_fault is not None:
            raise RuntimeError(self._interlocks.blocking_fault)
        if self._client.get_lifecycle_state(max_age_s=LIFECYCLE_MAX_AGE_S) != "active":
            raise RuntimeError("Q5 must report fresh ACTIVE with an active motion manager")
        graph = self._router.status()
        if not (graph["ros_publisher_available"] and graph["endpoint_query_available"]
                and graph["same_name_publisher_count"] == 1):
            raise RuntimeError("Q5 body publisher could not be verified")
        if any(p["node_name"] != "mpc_policy_node" for p in graph["other_publishers"]):
            raise RuntimeError("another publisher is present on the Q5 body command topic")
        if graph["head_owner"] not in (None, CARD):
            raise RuntimeError("another Q5 card owns the head")
        ensure_active(self._client, stop_event=self._shutdown)
        self._announce("activated", "READY -> ACTIVE")
        # Refresh MPC idle evidence because /activate_service can exceed MPC_MAX_AGE_S.
        self._interlocks.prime()

    def _check_hardware(self, now):
        if self._interlocks is None or not self._interlocks.idle(now):
            raise RuntimeError("Q5 MPC idle state has not been confirmed")
        if self._interlocks.blocking_fault is not None:
            raise RuntimeError(self._interlocks.blocking_fault)
        state = self._client.sensor_snapshot("robot_status")
        age = state.get("age_ms")
        if (state.get("state") != 4 or not state.get("fresh") or age is None
                or not 0 <= age <= FSM_AGE_MS
                or self._client.get_lifecycle_state(max_age_s=LIFECYCLE_MAX_AGE_S) != "active"):
            raise RuntimeError("Q5 must report fresh ACTIVE with an active motion manager")
        graph = self._router.status()
        if not (graph["ros_publisher_available"] and graph["endpoint_query_available"]
                and graph["same_name_publisher_count"] == 1):
            raise RuntimeError("Q5 body publisher could not be verified")
        if any(p["node_name"] != "mpc_policy_node" for p in graph["other_publishers"]):
            raise RuntimeError("another publisher is present on the Q5 body command topic")
        if self._state in ("loading", "running") and graph["head_owner"] != CARD:
            raise RuntimeError("Q5 head command ownership was lost")
        return self._feedback(required=True)

    def _publish(self, positions):
        if not self._router.publish(positions, head_owner=CARD):
            raise RuntimeError("Q5 body publisher could not send the neck command")
        self._counts["published"] += 1

    def _apply(self, values, _gripper):
        now = time.monotonic()
        if self._dry_run:
            actual = self._feedback() or self._target or dict.fromkeys(JOINTS, 0.0)
        else:
            actual = self._check_hardware(now)
        self._last_twist = tuple(values)
        if values[4] == values[5] == 0.0:
            self._hold(actual)
            if self._dry_run:
                self._counts["dry_run"] += 1
            return
        dt = TICK_S if self._last_apply is None else _clamp(now - self._last_apply, 0.0, MAX_INTEGRATION_S)
        previous = actual if self._last_apply is None else self._target
        lead = math.radians(self._settings["max_lead_deg"])
        target = {}
        for name, speed, sign, was_moving in zip(JOINTS, values[4:], self._signs, self._moving_axes):
            position = actual[name]
            lo, hi = self._soft_limits[name]
            # Inside the margin, allow holding or moving inward at the commanded
            # rate without forcing a jump to the soft boundary.
            lo = max(min(lo, position), position - lead)
            hi = min(max(hi, position), position + lead)
            if speed:
                target[name] = _clamp(previous[name] + sign * speed * dt, lo, hi)
            else:
                target[name] = position if was_moving else _clamp(previous[name], lo, hi)
        if self._dry_run:
            self._counts["dry_run"] += 1
        else:
            self._needs_hold = True
            self._hold_status = "pending"
            self._publish(target)
        self._target, self._last_apply = target, now
        self._moving_axes = (values[4] != 0.0, values[5] != 0.0)

    def _hold(self, actual=None):
        if self._needs_hold:
            if actual is None:
                actual = self._check_hardware(time.monotonic())
            self._publish(actual)
            self._counts["holds"] += 1
            self._needs_hold = False
            self._hold_status = "sent"
        self._target, self._last_apply = actual, None
        self._moving_axes = (False, False)

    def _watchdog(self):
        self._hold()
        self._last_twist = (0.0,) * 6
        self._sink.rebase(self._last_twist)
        self._last_verdict, self._reason = "hold", "command stream timed out"
        self._awaiting_motion = True

    def _is_fresh_resume_command(self, payload, now_wall_ms):
        if not isinstance(payload, dict) or payload.get("schema") != "motus.control/1":
            return False
        if payload.get("gripper") is not None:
            return False
        stamp = payload.get("stamp_ms")
        obs = payload.get("obs_stamp_ms")
        ttl = payload.get("ttl_ms")
        for val in (stamp, obs, ttl):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                return False
        if not 0 < ttl <= WATCHDOG_MS:
            return False
        if stamp <= self._resume_not_before_wall_ms:
            return False
        age = now_wall_ms - stamp
        obs_age = now_wall_ms - obs
        if age < -100 or obs_age < -100:
            return False
        if age >= ttl or obs_age >= MAX_OBS_AGE_MS:
            return False
        return True

    def _poll_standby(self):
        if not (self._auto_resume_armed and self._standby_session is not None and self._bridge is not None):
            return
        session = self._standby_session
        sub_state = self._bridge.head_servo_subscription(session)
        if sub_state == "pending":
            return
        if sub_state != "ready":
            raise RuntimeError(f"head_servo input subscription {sub_state}")

        incoming = []
        for _ in range(HEAD_ZERO_QUEUE_DEPTH + 2):
            command = self._bridge.pop_head_command(session, stops_only=False)
            if command is None:
                break
            incoming.append(command)
        if not incoming:
            return

        now_mono = time.monotonic()
        now_wall_ms = int(time.time() * 1000)
        head_busy = self._router.status()["head_owner"] is not None
        if head_busy:
            self._resume_not_before_wall_ms = max(self._resume_not_before_wall_ms, now_wall_ms)

        trigger = None
        for idx, (data, _is_stop) in enumerate(incoming):
            try:
                payload = json.loads(data)
            except (ValueError, TypeError, RecursionError):
                continue
            if not isinstance(payload, dict) or payload.get("schema") != "motus.control/1":
                continue
            if head_busy:
                self._last_blocked_cmd_mono = now_mono
                continue
            if not self._is_fresh_resume_command(payload, now_wall_ms):
                stamp = payload.get("stamp_ms")
                if (
                    not isinstance(stamp, bool)
                    and isinstance(stamp, (int, float))
                    and math.isfinite(stamp)
                    and now_wall_ms - stamp <= WATCHDOG_MS
                ):
                    self._last_blocked_cmd_mono = now_mono
                continue
            if (
                self._last_blocked_cmd_mono is not None
                and now_mono - self._last_blocked_cmd_mono < AUTO_RESUME_QUIET_S
            ):
                # Unfinished interrupted stream is still talking: keep blocking!
                self._last_blocked_cmd_mono = now_mono
                continue
            trigger = incoming[idx:]
            break

        if trigger is None:
            return

        _, _, _, parsed = self._candidate({})
        sink = ControlSink(
            parsed, self._apply, on_watchdog=self._watchdog, on_abort=self._watchdog,
            max_ttl_ms=WATCHDOG_MS, future_tolerance_ms=100,
            min_stamp_ms=self._resume_not_before_wall_ms + 1,
            require_observation=True, require_live_lease=True, hold_on_command_expiry=True,
        )
        sink.rebase([0.0] * 6)
        if not self._dry_run:
            if self._interlocks is None:
                self._reason = "Q5 interlocks unavailable"
                return
            try:
                self._interlocks.prime()
                self._maybe_activate_from_ready()
                self._check_hardware(time.monotonic())
                if not self._router.acquire(CARD):
                    self._reason = "another Q5 card owns the head"
                    return
            except (RuntimeError, ValueError, OSError) as exc:
                self._reason = str(exc)
                return

        prev_reason = self._pause_reason
        self._session = session
        self._standby_session = None
        self._sink = sink
        self._subscription = "ready"
        self._last_twist = (0.0,) * 6
        self._target = self._last_apply = self._last_verdict = None
        self._hold_status = "not_needed"
        self._awaiting_motion = False
        self._auto_resume_armed = False
        self._pause_reason = ""
        self._last_blocked_cmd_mono = None
        self._fault = self._reason = ""
        self._state = "running"
        self._announce("auto_resumed", prev_reason or self._topic)

        stopped = False
        for data, is_stop in trigger:
            if stopped and not is_stop:
                break
            applied = self._submit_command(data)
            if not is_stop:
                break
            stopped |= applied

    def _poll(self):
        if self._state == "paused":
            self._poll_standby()
            return
        if self._state not in ("loading", "running"):
            return
        now = time.monotonic()
        if not self._dry_run:
            self._interlocks.poll(now)
        self._subscription = self._bridge.head_servo_subscription(self._session)
        if self._subscription == "pending" and now >= self._subscription_deadline:
            self._subscription = "timeout"
        if self._subscription == "pending":
            return
        if self._subscription != "ready":
            raise RuntimeError(f"head_servo input subscription {self._subscription}")
        was_holding = self._sink.holding
        outcome = self._sink.tick()
        if not was_holding and self._sink.holding:
            self._announce("watchdog_hold", self._reason)
        if outcome is not None and outcome.verdict == Verdict.ABORTED:
            self._announce("watchdog_stood_down", outcome.reason)
        # _apply checks hardware before publishing. Also check quiet ticks
        # and rejected packets without querying the graph twice per command.
        if not self._drain() and not self._dry_run:
            self._check_hardware(time.monotonic())
        if self._state == "loading":
            self._state = "running"
            self._announce(self._ready_event, self._topic)

    def _drain(self):
        # Drain queued stops, but never restart motion in the same tick as a hold.
        stopped = False
        for _ in range(HEAD_ZERO_QUEUE_DEPTH + 1):
            command = self._bridge.pop_head_command(self._session, stops_only=stopped)
            if command is None:
                break
            data, is_stop = command
            applied = self._submit_command(data)
            if not is_stop:
                return applied
            stopped |= applied
        return stopped

    def _submit_command(self, data):
        self._counts["received"] += 1
        try:
            payload = json.loads(data)
        except (ValueError, TypeError, RecursionError):
            self._counts["malformed"] += 1
            self._last_verdict, self._reason = "rejected", "invalid command JSON"
            return False
        if isinstance(payload, dict) and payload.get("gripper") is not None:
            self._counts["malformed"] += 1
            self._last_verdict, self._reason = "rejected", "head_servo has no gripper input"
            return False
        if isinstance(payload, dict) and payload.get("schema") == "motus.control/1":
            self._last_cmd_mono = time.monotonic()
        was_holding = self._sink.holding
        outcome = self._sink.submit(payload)
        if outcome.applied and self._awaiting_motion and any(outcome.values):
            self._awaiting_motion = False
            self._announce("watchdog_recovered")
        elif outcome.applied and was_holding:
            self._announce("stream_restored", "valid zero velocity")
        self._last_verdict = outcome.verdict.value
        self._reason = outcome.reason or ""
        return outcome.applied

    def _run(self):
        while not self._shutdown.wait(TICK_S):
            with self._lock:
                try:
                    self._poll()
                except Exception as exc:
                    self._fault = self._reason = str(exc)
                    self._announce("fault", self._fault)
                    self._deactivate("error" if self._state == "loading" else "paused")


def make_plugin(config, namespace, executor, client, router=None, bridge=None):
    return Plugin(config, namespace, executor, client, router=router, bridge=bridge)
