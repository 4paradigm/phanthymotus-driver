"""Head-only position control via the Helios iNex HMI protocol."""

import asyncio
import logging
import math
import os
import threading
import time
from functools import partial
from uuid import uuid4

import aiohttp

from common.logsafe import scrub
from common.vendor_runtime import action_schema, tool
from .arm_teach import core_tls_context


TOPICS = ("joint/state", "robot/system_status", "safety/estop_status", "plan/status")
GROUPS = {"waist": ("body", 4), "head": ("head", 2),
          "left_arm": ("left_arm", 7), "right_arm": ("right_arm", 7)}
# Estimated software deadband for settled feedback, also the exclusive lower
# bound for gesture amplitude. This is not a measured head accuracy rating.
HEAD_TARGET_TOLERANCE_DEG = 0.5
# iNex SDK 1.0.3 defines three independent fields. robot_config.h:45
# identifies head motion, robot_manager_msgs.h:69 maps bit 2 to body and
# bit 3 to head. hardware_types.h:27 calls group 4 External. Verify its
# head-only routing on the target HMI before enabling automatic power.
HEAD_SERVO_GROUP = 4
HEAD_MOTION_PART = 3
HEAD_POWER_MASK = 1 << 3
JOINT_POSITION_PROFILE = 1
CONTROLLER_IDLE, CONTROLLER_READY, CONTROLLER_RUNNING = 0, 1, 2
# Nominal joint limits from the factory Helios-2.1 URDF, in yaw/pitch order.
HEAD_MODEL_LIMITS_DEG = ((-90.0, 90.0), (-30.0, 40.0))
HEAD_YAW_AMPLITUDE_MAX_DEG = min(-HEAD_MODEL_LIMITS_DEG[0][0], HEAD_MODEL_LIMITS_DEG[0][1])
# head_joint_max_vel_deg_s in the Helios-2.1 iNex motion configuration.
HEAD_PTP_MAX_SPEED_DEG_S = 25.0
HEAD_PTP_MIN_SPEED_DEG_S = HEAD_PTP_MAX_SPEED_DEG_S / 100  # iNex HMI minimum: 1%.
# Driver scheduling estimates, not measured firmware deadlines. Keep 13 s
# of Core's 65 s for cleanup (halt and release RPCs, planner confirmation)
# and ACP retries. Socket close and scheduling delays are not guaranteed.
ACP_TIMEOUT_SECONDS = 65
RPC_TIMEOUT_S = 0.45
HALT_CONFIRM_S = 2.0  # Same observation window as joint_controller.START_READY_TIMEOUT_S.
ACP_ATTEMPTS = 3
ACP_REQUEST_S = 3
ACP_BACKOFF_S = 0.3
# 2 * 0.45 + 2.0 + 3 * 3 + 2 * 0.3 = 12.5 s, rounded up to 13 s.
CLEANUP_RESERVE_S = math.ceil(2 * RPC_TIMEOUT_S + HALT_CONFIRM_S
                              + ACP_ATTEMPTS * ACP_REQUEST_S + (ACP_ATTEMPTS - 1) * ACP_BACKOFF_S)
MAX_SEQUENCE_SECONDS = ACP_TIMEOUT_SECONDS - CLEANUP_RESERVE_S
# Give a delayed MCP write about one ACP retry window (9.6 s rounded
# up) from worker start. It must not add 10 s after a full sequence.
MCP_RESPONSE_TIMEOUT_SECONDS = 10.0
# Cap startup at roughly 60% of the sequence budget. The planned motion
# time is always reserved first, even when a power reply is slow.
POWER_ON_TIMEOUT_S = 30.0
# Match TeachSession's 1 s stale-sample cutoff for this same iNex stream.
FEEDBACK_MAX_AGE_S = 1.0
LOCAL_HEAD_CONTROL_URL = "ws://127.0.0.1:8888/ws"
DEFAULT_HEAD_CONTROL_ENABLED = False
# Single-reader estimate. A 0.15 s interval plus one 0.1 s receive poll
# leaves 0.15 s for normal jitter relative to the joint driver's 0.4 s beat.
LEASE_INTERVAL_S = 0.15
logger = logging.getLogger(__name__)
AMPLITUDES = {
    "nod": ("nod_amplitude", 12, HEAD_MODEL_LIMITS_DEG[1][1], "Nod pitch (°)"),
    "shake": ("shake_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "Shake yaw per side (°)"),
    "scan": ("scan_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "Scan yaw per side (°)"),
}
MOTION_ACTION_PARAMS = {
    "nod": ["nod_amplitude", "cycles", "speed"],
    "shake": ["shake_amplitude", "cycles", "speed"],
    "scan": ["scan_amplitude", "scan_hold", "cycles", "speed"],
    "reset": ["speed"],
}


def _parameter(label, minimum, maximum, default, *, integer=False, exclusive=False):
    bounds = f">{minimum:g}, ≤{maximum:g}" if exclusive else f"{minimum:g}–{maximum:g}"
    return {
        "type": "integer" if integer else "number",
        "exclusiveMinimum" if exclusive else "minimum": minimum,
        "maximum": maximum, "default": default,
        "description": f"Range {bounds}. Default {default:g}. {label}.",
    }


PARAMETERS = {
    "cycles": _parameter("Cycles (integer)", 1, 5, 2, integer=True),
    "speed": _parameter("Head speed (°/s)", HEAD_PTP_MIN_SPEED_DEG_S, HEAD_PTP_MAX_SPEED_DEG_S, HEAD_PTP_MAX_SPEED_DEG_S),
    "scan_hold": _parameter("Dwell per side (s)", 0.2, 3, 1),
    **{name: _parameter(label, HEAD_TARGET_TOLERANCE_DEG, maximum, default, exclusive=True)
       for name, default, maximum, label in AMPLITUDES.values()},
}


def _motion_values(action, args):
    values = {}
    for name in MOTION_ACTION_PARAMS[action]:
        spec = PARAMETERS[name]
        value = args.get(name, spec["default"])
        exclusive = "exclusiveMinimum" in spec
        minimum = spec["exclusiveMinimum"] if exclusive else spec["minimum"]
        maximum = spec["maximum"]
        if (type(value) not in (int, float) or
                spec["type"] == "integer" and type(value) is not int or
                not minimum <= value <= maximum or exclusive and value == minimum):
            lower_bound = "大于" if exclusive else "大于等于"
            raise ValueError(f"{name} 必须{lower_bound} {minimum:g} 且小于等于 {maximum:g}"
                             + ("且为整数" if spec["type"] == "integer" else ""))
        values[name] = value
    return values


class InexRpcError(RuntimeError):
    """The iNex server explicitly rejected a JSON-RPC request."""


class HeadMotionCancelled(RuntimeError):
    """The operator stopped the gesture before it completed."""


def completion_callback():
    endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
    cert = os.getenv("AGENT_CORE_CA_CERT")
    if cert is not None and not cert.strip():
        raise ValueError("Empty Core CA path")
    # Load the mounted certificate before admitting motion, as in TeachingCard.
    return partial(notify_completion, core_url=endpoint, context=core_tls_context(endpoint))


async def notify_completion(action_id, status, result, *, core_url, context):
    # notify_core accepts an HTTP success alone. Head completion additionally
    # requires a JSON acknowledgement for this exact action before rearming.
    payload = {"action_id": action_id, "status": status, "result": result,
               "tool": HeliosHead.PREFIX, "ts": time.time()}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=ACP_REQUEST_S)) as client:
        for attempt in range(ACP_ATTEMPTS):
            try:
                async with client.post(
                    f"{core_url}/api/acp/complete", json=payload, ssl=context,
                    allow_redirects=False,
                ) as response:
                    if response.status != 200:
                        raise RuntimeError(f"Agent Core completion HTTP {response.status}")
                    ack = await response.json()
                if isinstance(ack, dict) and ack.get("ok") is True and ack.get("action_id") == action_id:
                    return
                raise RuntimeError("Agent Core did not acknowledge the action ID")
            except (aiohttp.ClientError, asyncio.TimeoutError, ValueError, RuntimeError):
                if attempt + 1 == ACP_ATTEMPTS:
                    raise
                await asyncio.sleep(ACP_BACKOFF_S)


class InexHeadSession:
    def __init__(self, socket, cancelled):
        self.socket = socket
        self.cancelled = cancelled
        self.serial = 0
        self.state = {}
        self.owned = False
        self.next_beat = 0.0
        self.pending = {}
        self.motion_requested = False

    def control_transferred(self):
        self.owned = False
        if self.motion_requested:
            raise RuntimeError("iNex 控制权已转移，未确认头部停止，请立即在 HMI 核对头部状态")
        raise RuntimeError("iNex 控制权已转移，请在 HMI 核对头部状态")

    async def receive(self, timeout, *, renew=True):
        # One socket reader, even while a slow power-on RPC is in flight.
        if renew and self.owned and time.monotonic() >= self.next_beat:
            await self.renew_lease()
            return
        try:
            message = await self.socket.receive_json(timeout=min(timeout, 0.1))
        except asyncio.TimeoutError:
            return
        method = message.get("method")
        if method == "session/control" and self.owned:
            control = message.get("params")
            if not isinstance(control, dict) or control.get("mine") is not True:
                self.control_transferred()
        if method in TOPICS:
            self.state[method] = (time.monotonic(), message["params"])
        # A command reply may arrive while we are waiting for its heartbeat.
        request_id = message.get("id")
        if type(request_id) is int and request_id in self.pending:
            self.pending[request_id] = message

    async def rpc(self, method, params, timeout=RPC_TIMEOUT_S, *, check_feedback=None):
        self.serial += 1
        request_id = self.serial
        deadline = time.monotonic() + timeout
        await asyncio.wait_for(self.socket.send_json({"jsonrpc": "2.0", "id": request_id,
                                                      "method": method, "params": params}), timeout)
        self.pending[request_id] = None
        renew = not method.startswith("session/") and method != "robot/halt"
        try:
            while self.pending[request_id] is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"iNex timeout during {method}")
                await self.receive(remaining, renew=renew)
                if check_feedback is not None:
                    check_feedback()
            response = self.pending[request_id]
        finally:
            del self.pending[request_id]
        error = response.get("error")
        if error is not None:
            code = error.get("code") if isinstance(error, dict) else None
            suffix = f" (code {code})" if type(code) is int else ""
            raise InexRpcError(f"iNex rejected {method}{suffix}")
        result = response.get("result")
        if not isinstance(result, dict):
            raise InexRpcError(f"Invalid iNex reply to {method}")
        for field in ("status", "error_code", "reject_reason"):
            if field in result and (type(result[field]) is not int or result[field] != 0):
                raise InexRpcError(f"iNex rejected {method} ({field})")
        return result

    async def renew_lease(self):
        reply = await self.rpc("session/heartbeat", {})
        if reply.get("mine") is False:
            self.control_transferred()
        if reply.get("ok", True) is not True:
            raise RuntimeError("iNex 控制权续期失败")
        # Some HMI versions only acknowledge the heartbeat with ok.
        if "mine" not in reply and reply.get("ok") is True:
            reply = await self.rpc("session/status", {})
        if reply.get("mine") is False:
            self.control_transferred()
        if reply.get("mine") is not True:
            raise RuntimeError("无法确认 iNex 头部控制权")
        self.next_beat = time.monotonic() + LEASE_INTERVAL_S

    async def require_available_control(self):
        status = await self.rpc("session/status", {}, timeout=2)
        if not isinstance(status, dict) or type(status.get("held")) is not bool:
            raise RuntimeError("无法确认 iNex 控制权状态")
        if status["held"]:
            owner = status.get("owner_name")
            owner = owner.strip()[:60] if isinstance(owner, str) else ""
            raise RuntimeError(
                f"iNex 控制权由「{owner or '其他会话'}」持有。请由当前操作员释放后再执行。"
            )

    async def acquire_control(self):
        await self.require_available_control()
        try:
            reply = await self.rpc("session/acquire",
                                   {"force": False, "name": "Motus Helios Head"},
                                   timeout=2)
        except InexRpcError:
            # Another client may have acquired control since our status query.
            await self.require_available_control()
            raise
        if not isinstance(reply, dict) or reply.get("mine") is not True:
            await self.require_available_control()
            raise RuntimeError("iNex 未确认授予控制权")
        self.owned = True
        self.next_beat = time.monotonic() + LEASE_INTERVAL_S

    def check(self, *, require_power=True):
        if self.cancelled.is_set():
            raise HeadMotionCancelled("Head action cancelled")
        if any(topic not in self.state or time.monotonic() - self.state[topic][0] > FEEDBACK_MAX_AGE_S
               for topic in TOPICS):
            raise RuntimeError("Missing or stale iNex feedback")
        estop = self.state[TOPICS[2]][1].get("estop_active")
        if estop is not False and not (type(estop) is int and estop == 0):
            raise RuntimeError("Emergency stop active or unknown")
        system = self.state[TOPICS[1]][1]
        power = system.get("powered_mask")
        if type(power) is not int or power < 0:
            raise RuntimeError("Invalid iNex power feedback")
        if require_power and not power & HEAD_POWER_MASK:
            raise RuntimeError("Head is not powered")
        profile = system.get("profile")
        if type(profile) is not int or profile != JOINT_POSITION_PROFILE:
            raise RuntimeError("iNex 当前未处于关节位置控制模式")
        allowed_states = ((CONTROLLER_READY, CONTROLLER_RUNNING) if require_power
                          else (CONTROLLER_IDLE, CONTROLLER_READY, CONTROLLER_RUNNING))
        state = system.get("state")
        if type(state) is not int or state not in allowed_states:
            raise RuntimeError("iNex 控制器当前未就绪")
        plan = self.state[TOPICS[3]][1]
        states = [plan.get(group, {}).get("planner_state")
                  for group in ("body", "left_arm", "right_arm")]
        # This firmware can omit the head planner when idle.
        if "head" in plan:
            states.append(plan["head"].get("planner_state"))
        if any(type(state) is not int or state not in (0, 1, 2, 3) for state in states):
            raise RuntimeError("Unknown or failed planner state")
        active = plan.get("global_active")
        if type(active) is not int or active not in (0, 1):
            raise RuntimeError("Unknown planner activity")
        return bool(active or any(state in (1, 2) for state in states))

    async def head_limits(self):
        reply = await self.rpc("robot/get_soft_limits", {"part": HEAD_MOTION_PART}, timeout=2)
        if not isinstance(reply, dict):
            raise RuntimeError("iNex 未返回有效的头部软限位")
        status, axes = reply.get("status"), reply.get("n")
        if type(status) is not int or status != 0 or type(axes) is not int or axes != 2:
            raise RuntimeError("iNex 未返回有效的头部软限位")
        lower, upper = reply.get("q_min_deg"), reply.get("q_max_deg")
        if (not isinstance(lower, list) or not isinstance(upper, list)
                or len(lower) != 2 or len(upper) != 2
                or not all(type(value) in (int, float) and math.isfinite(value)
                           for value in (*lower, *upper))
                or any(low >= high for low, high in zip(lower, upper))):
            raise RuntimeError("iNex 返回的头部软限位无效")
        return tuple(zip(lower, upper))

    async def ensure_head_power(self, deadline):
        def check_idle():
            if self.check(require_power=False):
                raise RuntimeError("iNex planner is busy")
            if self.state[TOPICS[1]][1]["state"] not in (CONTROLLER_IDLE, CONTROLLER_READY):
                raise RuntimeError("iNex 控制器当前未就绪")

        check_idle()
        if self.state[TOPICS[1]][1]["powered_mask"] & HEAD_POWER_MASK:
            return
        await self.renew_lease()
        check_idle()
        self.positions()
        if self.state[TOPICS[1]][1]["powered_mask"] & HEAD_POWER_MASK:
            return
        requested_at = time.monotonic()
        deadline = min(deadline, requested_at + POWER_ON_TIMEOUT_S)
        if deadline <= requested_at:
            raise TimeoutError("剩余时间不足，无法为头部上电")
        reply = await self.rpc("robot/power_on", {"group": HEAD_SERVO_GROUP},
                               timeout=deadline - requested_at, check_feedback=check_idle)
        if not isinstance(reply, dict) or type(reply.get("code")) is not int or reply["code"] != 0:
            code = reply.get("code") if isinstance(reply, dict) else None
            suffix = f"（iNex code {code}）" if type(code) is int else ""
            raise RuntimeError(f"iNex 头部上电失败{suffix}")
        while time.monotonic() < deadline:
            check_idle()
            stamp, status = self.state[TOPICS[1]]
            if (stamp >= requested_at and status["powered_mask"] & HEAD_POWER_MASK
                    and status["state"] == CONTROLLER_READY):
                return
            await self.receive(min(0.1, max(0.001, deadline - time.monotonic())))
        raise TimeoutError("未收到 iNex 头部上电确认")

    def positions(self):
        raw = self.state[TOPICS[0]][1]["pos"]
        positions = {}
        for source, (target, count) in GROUPS.items():
            values = raw[source]
            if (not isinstance(values, list) or len(values) != count or
                    any(type(value) not in (int, float) or not math.isfinite(value)
                        for value in values)):
                raise RuntimeError("Invalid iNex joint feedback")
            positions[target] = [math.degrees(value) for value in values]
        return positions

    async def move(self, target, speed_deg_s):
        if self.check():
            raise RuntimeError("iNex planner is busy")
        current = self.positions()["head"]
        travel_deg = max(abs(a - b) for a, b in zip(current, target))
        if travel_deg <= HEAD_TARGET_TOLERANCE_DEG:
            return
        await self.renew_lease()
        if self.check():
            raise RuntimeError("iNex planner became busy")
        positions = self.positions()
        positions["head"] = target
        self.motion_requested = True
        reply = await self.rpc("robot/start_movetojoint", dict(
            positions, part=HEAD_MOTION_PART, speed_scale=speed_deg_s / HEAD_PTP_MAX_SPEED_DEG_S,
        ))
        active = reply.get("motion_active") if isinstance(reply, dict) else None
        if type(active) is not int or active != 1:
            raise RuntimeError("iNex did not start head motion")
        # Estimate twice constant-speed travel for acceleration/deceleration
        # plus 4 s for dispatch and settling. Keep an 8 s floor for short
        # moves. The outer sequence deadline can expire sooner.
        wait_seconds = max(8.0, 4.0 + 2 * travel_deg / speed_deg_s)
        deadline = time.monotonic() + wait_seconds
        while time.monotonic() < deadline:
            moving = self.check()
            if not moving and all(abs(a - b) <= HEAD_TARGET_TOLERANCE_DEG
                                  for a, b in zip(self.positions()["head"], target)):
                self.motion_requested = False
                return
            await self.receive(0.08)
        actual = [round(angle, 2) for angle in self.positions()["head"]]
        raise TimeoutError(
            f"头部在 {wait_seconds:.1f} 秒内未到位。目标 {target}°，实测 {actual}°。"
        )

    async def dwell(self, seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            if self.check():
                raise RuntimeError("左右观察停留期间 iNex 规划器启动了其他运动")
            await self.receive(remaining)

    async def halt(self):
        reply = await self.rpc("robot/halt", {"part": HEAD_MOTION_PART, "brake_level": 0})
        if not ({"status", "error_code"} & reply.keys()) or reply.get("ok", True) is not True:
            raise InexRpcError("iNex did not acknowledge robot/halt")
        # Ignore idle feedback cached before the stop acknowledgement.
        self.state.pop("plan/status", None)
        self.state.pop("joint/state", None)
        deadline = time.monotonic() + HALT_CONFIRM_S
        while (remaining := deadline - time.monotonic()) > 0:
            await self.receive(remaining)
            if "plan/status" in self.state and "joint/state" in self.state:
                plan = self.state["plan/status"][1]
                active = plan.get("global_active")
                planner = plan["head"].get("planner_state") if "head" in plan else 0
                if type(active) is int and active == 0 and type(planner) is int and planner in (0, 3):
                    self.positions()
                    return
        raise TimeoutError("未确认头部规划器停止")

    async def close(self):
        if not self.owned:
            # No authority to interrupt another operator. HMI takeover is
            # not proof of standstill. Propagate the control error to Core.
            return
        try:
            if self.motion_requested:
                await self.halt()
        except Exception as exc:
            logger.error("Head robot/halt failed: %s", scrub(str(exc)) or type(exc).__name__)
            raise RuntimeError("未确认头部停止，请立即在 HMI 核对头部状态") from exc
        finally:
            if self.owned:
                try:
                    await self.rpc("session/release", {})
                    self.owned = False
                except Exception as exc:
                    logger.warning("Head control release failed: %s", scrub(str(exc)) or type(exc).__name__)


class _AdmittedHeadAction(str):
    """Carry an action's reply gate through the runtime as a JSON string."""

    __slots__ = ("response_written",)
    response_mark = "head_gesture_admitted"

    def __new__(cls, action_id):
        admitted = super().__new__(cls, action_id)
        admitted.response_written = threading.Event()
        return admitted


class HeliosHead:
    PREFIX = "head_gesture"

    def __init__(self, config, *, motion_gate=None):
        self.motion_gate = motion_gate
        configured_url = os.environ.get("HELIOS_HEAD_CONTROL_URL") or config.get("head_control_url")
        self.url = configured_url or LOCAL_HEAD_CONTROL_URL
        self.motion_enabled = DEFAULT_HEAD_CONTROL_ENABLED
        self.lock = threading.Lock()
        self.cancelled = None
        self.worker = None
        self.completion_failed = False

    def start(self):
        pass

    def _request_cancel(self):
        with self.lock:
            if self.cancelled is not None:
                self.cancelled.set()
            return self.worker

    def stop(self):
        worker = self._request_cancel()
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=5.0)

    def get_tool(self):
        motion_actions = list(MOTION_ACTION_PARAMS)
        actions = {action: ([*params, "confirm_motion"], action) for action, params in MOTION_ACTION_PARAMS.items()}
        actions["cancel"] = ([], "Cancel the current gesture")
        schema = action_schema(actions, {
            "confirm_motion": {"type": "boolean", "const": True,
                               "description": "Confirm the head can safely power on and move."},
            **{name: spec.copy() for name, spec in PARAMETERS.items()},
        })
        schema["properties"]["action"]["default"] = "nod"
        for action in motion_actions:
            schema["x-action-params"][action]["required"] = ["confirm_motion"]
        schema.update({
            "allOf": [{"if": {"properties": {"action": {"enum": motion_actions}}},
                       "then": {"required": ["confirm_motion"]}}],
            "x-is-dangerous": True,
            "x-completion": {"actions": motion_actions, "timeout": ACP_TIMEOUT_SECONDS},
            "x-hooks": {"on_interrupt_motion": {"action": "cancel"}, "on_interrupt_all": {"action": "cancel"}},
            "x-resource": "head",
        })
        definition = tool(self.PREFIX, "actuator", "Nod, shake, scan, recenter or cancel a head gesture.", schema)
        definition["configSchema"] = {"type": "object", "properties": {
            "head_control": {"type": "string", "scope": "shared", "title": "Head Control",
                             "default": "enabled" if DEFAULT_HEAD_CONTROL_ENABLED else "disabled",
                             "oneOf": [{"const": "disabled", "title": "Disabled"},
                                       {"const": "enabled", "title": "Enabled"}]},
        }}
        return definition

    def dispatch(self, action, args):
        if action == "start":
            with self.lock:
                if self.cancelled is None:
                    self.completion_failed = False
                return {"state": "ready", "motion_enabled": self.motion_enabled}
        if action == "info":
            with self.lock:
                state = "running" if self.cancelled is not None else "ready"
                return {
                    "state": state,
                    "motion_enabled": self.motion_enabled,
                    "completion_failed": self.completion_failed,
                }
        if action == "config":
            selection = args.get("head_control")
            if selection not in (None, "disabled", "enabled"):
                return {"error": "head_control 必须为 enabled 或 disabled"}
            with self.lock:
                if selection is not None:
                    self.motion_enabled = selection == "enabled"
                    if not self.motion_enabled and self.cancelled is not None:
                        self.cancelled.set()
                return {"state": "configured", "motion_enabled": self.motion_enabled}
        if action in ("stop", "cancel"):
            self._request_cancel()
            return {"state": "idle" if action == "stop" else "cancel_requested"}
        if action not in MOTION_ACTION_PARAMS:
            return {"error": "未知头部动作"}
        if args.get("confirm_motion") is not True:
            return {"error": "请确认头部周围安全，并传入 confirm_motion=true"}
        try:
            values = _motion_values(action, args)
            waypoints = self.build_waypoints(action, values)
        except ValueError as exc:
            return {"error": str(exc)}

        speed = values["speed"]
        result = {
            "targets_deg": [target for target, _ in waypoints],
            "speed_deg_s": speed,
        }
        with self.lock:
            if not self.motion_enabled:
                return {"error": "请在 Motus 卡片设置中启用 iNex 头部控制"}
            if self.completion_failed:
                return {"error": "上次动作回执未获 Core 确认，请检查 Core 连接并重启驱动"}
            if self.cancelled is not None:
                return {"error": "Head action already running"}
            try:
                callback = completion_callback()
            except (OSError, ValueError, RuntimeError):
                return {"error": "无法初始化回执，请检查 AGENT_CORE_URL 的 HTTPS 地址和 AGENT_CORE_CA_CERT 证书"}
            action_id = _AdmittedHeadAction(f"head_gesture_{uuid4().hex}")
            cancelled = threading.Event()
            worker = threading.Thread(
                target=self.run_action, args=(action_id, waypoints, speed, result, cancelled, callback),
                name="helios-head-gesture", daemon=True,
            )
            if self.motion_gate is not None and not self.motion_gate.acquire(blocking=False):
                return {"error": "已有示教会话，请先结束录制、拖动或回放"}
            self.cancelled = cancelled
            self.worker = worker
            try:
                worker.start()
            except RuntimeError:
                if self.motion_gate is not None:
                    self.motion_gate.release()
                self.cancelled = None
                self.worker = None
                return {"error": "Could not start head action worker"}
        return {"state": "running", "action_id": action_id, **result}

    def response_sent(self, action_id):
        if isinstance(action_id, _AdmittedHeadAction):
            action_id.response_written.set()

    def run_action(self, action_id, waypoints, speed, result, cancelled, callback):
        response_deadline = time.monotonic() + MCP_RESPONSE_TIMEOUT_SECONDS
        try:
            asyncio.run(self.execute(waypoints, speed, cancelled))
            status = "completed"
        except HeadMotionCancelled:
            status = "cancelled"
        except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError, ValueError,
                RuntimeError, TypeError, KeyError) as exc:
            status = "error"
            result = {**result, "error": str(exc) or type(exc).__name__}
        except Exception as exc:
            status = "error"
            result = {**result, "error": type(exc).__name__}
        finally:
            # execute() has released iNex control. A slow ACP reply must not hold the teaching lock.
            if self.motion_gate is not None:
                self.motion_gate.release()
        completion_failed = False
        try:
            if not action_id.response_written.wait(max(0, response_deadline - time.monotonic())):
                raise TimeoutError("MCP response hook did not release the completion")
            asyncio.run(callback(str(action_id), status, {"state": status, **result}))
        except (aiohttp.ClientError, asyncio.TimeoutError, OSError, ValueError, RuntimeError) as exc:
            completion_failed = True
            reason = scrub(str(exc)).replace("\r", " ").replace("\n", " ")[:180]
            print(f"[head_gesture] completion callback failed for {action_id}: "
                  f"{type(exc).__name__}: {reason}", flush=True)
        finally:
            with self.lock:
                self.completion_failed = completion_failed
                self.cancelled = None
                self.worker = None

    @staticmethod
    def build_waypoints(action, values):
        center = ((0, 0), 0)
        if action == "reset":
            return [center]
        amplitude = values[AMPLITUDES[action][0]]
        cycles = values["cycles"]
        if action == "nod":
            return [((0, amplitude), 0), center] * cycles
        if action == "scan":
            dwell = values["scan_hold"]
            return [((amplitude, 0), dwell), center, ((-amplitude, 0), dwell), center] * cycles
        return [((-amplitude, 0), 0), ((amplitude, 0), 0)] * cycles + [center]

    async def execute(self, waypoints, speed_deg_s, cancelled):
        sequence_deadline = time.monotonic() + MAX_SEQUENCE_SECONDS
        if cancelled.is_set():
            raise HeadMotionCancelled("Head action cancelled")
        async with aiohttp.ClientSession() as client:
            socket = await asyncio.wait_for(client.ws_connect(self.url), 5)
            async with socket:
                session = InexHeadSession(socket, cancelled)
                try:
                    await session.acquire_control()
                    await socket.send_json({"jsonrpc": "2.0", "method": "subscribe",
                                            "params": list(TOPICS)})
                    deadline = time.monotonic() + 2
                    while len(session.state) < len(TOPICS):
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            raise TimeoutError("Missing initial iNex feedback")
                        await session.receive(remaining)
                    if session.check(require_power=False):
                        raise RuntimeError("iNex planner is busy")
                    soft_limits = await session.head_limits()
                    # Never start this limited-range interface from a distant pose.
                    current = session.positions()["head"]
                    bounds = tuple((max(low, model_low), min(high, model_high))
                                   for (low, high), (model_low, model_high)
                                   in zip(soft_limits, HEAD_MODEL_LIMITS_DEG))
                    if any(low >= high for low, high in bounds):
                        raise RuntimeError("iNex 头部软限位与原厂模型没有有效交集")
                    if any(not low - HEAD_TARGET_TOLERANCE_DEG <= value <= high + HEAD_TARGET_TOLERANCE_DEG
                           for value, (low, high) in zip(current, bounds)):
                        raise RuntimeError("Current head pose is outside the allowed start range")
                    planned_seconds = 0.0
                    needs_motion = False
                    for target, hold in waypoints:
                        if any(not low <= value <= high for value, (low, high) in zip(target, bounds)):
                            raise ValueError(f"头部目标 {target} 超出 iNex 允许范围")
                        distance = max(abs(a - b) for a, b in zip(current, target))
                        needs_motion |= distance > HEAD_TARGET_TOLERANCE_DEG
                        # Estimate 0.8 s per point for heartbeat and start
                        # round trips plus settling, separate from dwell.
                        planned_seconds += distance / speed_deg_s + 0.8 + hold
                        current = target
                    if not needs_motion:
                        return
                    if planned_seconds > sequence_deadline - time.monotonic():
                        raise ValueError("预计动作时间过长，请减少次数、幅度或停留时间")
                    await session.ensure_head_power(sequence_deadline - planned_seconds)
                    remaining = sequence_deadline - time.monotonic()
                    if planned_seconds > remaining:
                        raise ValueError("等待头部上电后剩余时间不足，请缩短动作")

                    async def run_waypoints():
                        for target, hold in waypoints:
                            await session.move(list(target), speed_deg_s)
                            if hold:
                                await session.dwell(hold)

                    # Leave time for stop and release before the normal Core call deadline.
                    try:
                        await asyncio.wait_for(run_waypoints(), remaining)
                    except asyncio.TimeoutError as exc:
                        if str(exc):
                            raise
                        raise TimeoutError("头部动作等待超时，已终止本次序列") from exc
                finally:
                    await session.close()
