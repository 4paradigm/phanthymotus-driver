"""Helios head gestures with native iNexus RPC and iNex operator arbitration."""

import asyncio
import math
import os
import ssl
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

import aiohttp

from common.logsafe import scrub
from .inex_sdk import InexSdk


TOPICS = ("joint/state", "robot/system_status", "safety/estop_status", "plan/status")
GROUPS = {"waist": ("body", 4), "head": ("head", 2),
          "left_arm": ("left_arm", 7), "right_arm": ("right_arm", 7)}
HEAD_TARGET_TOLERANCE_DEG = 0.5
# Nominal position limits of the factory Rokae_Robot_2.1_AR5_v1.1 URDF, yaw then pitch.
HEAD_MODEL_LIMITS_DEG = ((-90.0, 90.0), (-30.0, 40.0))
HEAD_YAW_AMPLITUDE_MAX_DEG = min(-HEAD_MODEL_LIMITS_DEG[0][0], HEAD_MODEL_LIMITS_DEG[0][1])
# head_joint_max_vel_deg_s in /opt/inex/config/robot/motion_params.yaml (PTP).
HEAD_PTP_MAX_SPEED_DEG_S = 25.0
HEAD_PTP_MIN_SPEED_DEG_S = HEAD_PTP_MAX_SPEED_DEG_S / 100  # iNex HMI minimum is 1%.
HEAD_POWER_MASK = 1 << 3  # iNex RobotSystemStatus bit for the head.
MAX_SEQUENCE_SECONDS = 52.0
LOCAL_HEAD_CONTROL_URL = "ws://127.0.0.1:8888/ws"
AMPLITUDES = {
    "nod": ("nod_amplitude", 12, HEAD_MODEL_LIMITS_DEG[1][1], "点头俯仰幅度（度）"),
    "shake": ("shake_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "摇头每侧偏航幅度（度）"),
    "scan": ("scan_amplitude", 25, HEAD_YAW_AMPLITUDE_MAX_DEG, "左右观察每侧偏航幅度（度）"),
}
MOTION_ACTION_PARAMS = {
    "nod": ["nod_amplitude", "cycles", "speed"],
    "shake": ["shake_amplitude", "cycles", "speed"],
    "scan": ["scan_amplitude", "scan_hold", "cycles", "speed"],
    "reset": ["speed"],
}


class InexRpcError(RuntimeError):
    """The iNex server explicitly rejected a JSON-RPC request."""


class HeadMotionCancelled(RuntimeError):
    """The operator stopped the gesture before it completed."""


async def notify_completion(action_id, status, result):
    core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    endpoint = urlsplit(core_url)
    ca_file = os.environ.get("AGENT_CORE_CA_CERT") or None
    loopback = endpoint.hostname in {"localhost", "127.0.0.1", "::1"}
    if endpoint.scheme != "https" and not (endpoint.scheme == "http" and loopback):
        raise RuntimeError("Agent Core completion requires HTTPS outside loopback")
    context = ssl.create_default_context(cafile=ca_file)
    if loopback:
        # The local Core certificate can omit SAN. Keep CA verification when configured.
        context.check_hostname = False
        if not ca_file:
            context.verify_mode = ssl.CERT_NONE
    payload = {"action_id": action_id, "status": status, "result": result,
               "tool": HeliosHead.PREFIX, "ts": time.time()}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=3)) as client:
        for attempt in range(3):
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
                if attempt == 2:
                    raise
                await asyncio.sleep(0.3)


class InexHeadSession:
    def __init__(self, socket, cancelled, sdk):
        self.socket = socket
        self.cancelled = cancelled
        self.sdk = sdk
        self.serial = 0
        self.state = {}
        self.motion_requested = False

    async def receive(self, timeout):
        message = await self.socket.receive_json(timeout=timeout)
        if message.get("method") in TOPICS:
            self.state[message["method"]] = (time.monotonic(), message["params"])
        return message

    async def rpc(self, method, params, timeout=0.45):
        self.serial += 1
        request_id = self.serial
        await self.socket.send_json({"jsonrpc": "2.0", "id": request_id,
                                     "method": method, "params": params})
        deadline = time.monotonic() + timeout
        while True:
            response = await self.receive(max(0.001, deadline - time.monotonic()))
            if response.get("id") == request_id:
                if "error" in response:
                    error = response["error"]
                    code = error.get("code") if isinstance(error, dict) else None
                    suffix = f" (code {code})" if type(code) is int else ""
                    raise InexRpcError(f"iNex rejected {method}{suffix}")
                return response.get("result")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"iNex timeout during {method}")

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
                                   {"force": False, "name": "Motus Helios Head", "lease": ""},
                                   timeout=2)
        except InexRpcError:
            # Another client may have acquired control since our status query.
            await self.require_available_control()
            raise
        if not isinstance(reply, dict) or reply.get("mine") is not True:
            await self.require_available_control()
            raise RuntimeError("iNex 未确认授予控制权")

    async def heartbeat(self, hold):
        await self.rpc("session/heartbeat", {"hold": hold})
        status = await self.rpc("session/status", {})
        if not isinstance(status, dict) or status.get("mine") is not True:
            raise RuntimeError("iNex 控制权已失效")

    async def head_limits_deg(self):
        lower, upper = await self.sdk.head_limits(lambda: self.heartbeat(False))
        if not all(math.isfinite(value) for value in (*lower, *upper)):
            raise RuntimeError("iNexus SDK 未返回有效的头部软限位")
        limits = tuple((max(soft_min, model_min), min(soft_max, model_max))
                       for soft_min, soft_max, (model_min, model_max)
                       in zip(lower, upper, HEAD_MODEL_LIMITS_DEG))
        if any(low >= high for low, high in limits):
            raise RuntimeError("iNex 头部软限位与原厂模型没有有效交集")
        return limits

    def head_powered(self):
        mask = self.state[TOPICS[1]][1].get("powered_mask")
        if type(mask) is not int or mask < 0:
            raise RuntimeError("Invalid iNex power feedback")
        return bool(mask & HEAD_POWER_MASK)

    def check(self, *, require_power=True):
        if self.cancelled.is_set():
            raise HeadMotionCancelled("Head action cancelled")
        if any(topic not in self.state or time.monotonic() - self.state[topic][0] > 1
               for topic in TOPICS):
            raise RuntimeError("Missing or stale iNex feedback")
        if self.state[TOPICS[2]][1].get("estop_active") not in (0, False):
            raise RuntimeError("Emergency stop active or unknown")
        if not self.head_powered() and require_power:
            raise RuntimeError("Head is not powered")
        if require_power and self.state[TOPICS[1]][1].get("state") not in (
                self.sdk.wire.STATE_READY, self.sdk.wire.STATE_RUNNING):
            raise RuntimeError("iNex 控制器当前未就绪")
        plan = self.state[TOPICS[3]][1]
        states = [plan.get(group, {}).get("planner_state")
                  for group in ("body", "left_arm", "right_arm")]
        # This firmware can omit the head planner when idle.
        if "head" in plan:
            states.append(plan["head"].get("planner_state"))
        if any(state not in (0, 1, 2, 3) for state in states):
            raise RuntimeError("Unknown or failed planner state")
        active = plan.get("global_active")
        if active not in (0, 1):
            raise RuntimeError("Unknown planner activity")
        return bool(active or any(state in (1, 2) for state in states))

    async def ensure_head_power(self):
        if self.check(require_power=False):
            raise RuntimeError("iNex planner is busy")
        system = self.state[TOPICS[1]][1]
        if system.get("profile") != self.sdk.wire.MOTION_PROFILE_JOINT_POSITION:
            raise RuntimeError("请先在 iNex 选择关节位置控制模式")
        if system.get("state") not in (self.sdk.wire.STATE_IDLE, self.sdk.wire.STATE_READY):
            raise RuntimeError("iNex 控制器当前未就绪")
        if self.head_powered():
            return

        async def keep_control():
            await self.heartbeat(False)
            self.check(require_power=False)

        await keep_control()
        requested_at = time.monotonic()
        await self.sdk.power_on_head(keep_control)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            await keep_control()
            stamp, status = self.state[TOPICS[1]]
            if stamp >= requested_at and self.head_powered() and status.get("state") == self.sdk.wire.STATE_READY:
                return
            try:
                await self.receive(0.15)
            except asyncio.TimeoutError:
                pass
        raise TimeoutError("未收到 iNex 头部上电确认")

    def positions(self):
        raw = self.state[TOPICS[0]][1]["pos"]
        positions = {}
        for source, (target, count) in GROUPS.items():
            values = raw[source]
            if len(values) != count or not all(math.isfinite(value) for value in values):
                raise RuntimeError("Invalid iNex joint feedback")
            positions[target] = [math.degrees(value) for value in values]
        return positions

    async def move(self, target, speed):
        if self.check():
            raise RuntimeError("iNex planner is busy")
        positions = self.positions()
        current = positions["head"]
        travel_deg = max(abs(a - b) for a, b in zip(current, target))
        if travel_deg <= HEAD_TARGET_TOLERANCE_DEG:
            return
        positions["head"] = target
        await self.heartbeat(True)
        if self.check():
            raise RuntimeError("iNex planner became busy")
        self.motion_requested = True
        token = await self.sdk.move_head(positions, speed, lambda: self.heartbeat(True))
        wait_seconds = max(8.0, 4.0 + 2 * travel_deg / (speed * HEAD_PTP_MAX_SPEED_DEG_S))
        deadline = time.monotonic() + wait_seconds
        next_beat = 0
        sequence = 0
        while time.monotonic() < deadline:
            self.sdk.spin_once()
            heartbeat_due = time.monotonic() >= next_beat
            if heartbeat_due:
                await self.heartbeat(True)
            moving = self.check()
            if not moving and all(abs(a - b) <= HEAD_TARGET_TOLERANCE_DEG
                                  for a, b in zip(self.positions()["head"], target)):
                self.motion_requested = False
                return
            if heartbeat_due:
                sequence += 1
                self.sdk.motion_heartbeat(token, sequence)
                next_beat = time.monotonic() + 0.15
            try:
                await self.receive(0.08)
            except asyncio.TimeoutError:
                pass
        actual = [round(angle, 2) for angle in self.positions()["head"]]
        raise TimeoutError(
            f"头部在 {wait_seconds:.1f} 秒内未到位。目标 {target}°，实测 {actual}°。"
        )

    async def dwell(self, seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            if self.check():
                raise RuntimeError("左右观察停留期间 iNex 规划器启动了其他运动")
            try:
                await self.receive(min(0.1, remaining))
            except asyncio.TimeoutError:
                pass


class HeliosHead:
    PREFIX = "head_gesture"

    def __init__(self, config):
        configured_url = os.environ.get("HELIOS_HEAD_CONTROL_URL") or config.get("head_control_url")
        self.url = configured_url or LOCAL_HEAD_CONTROL_URL
        self.motion_enabled = bool(configured_url)
        self.lock = threading.Lock()
        self.cancelled = None
        self.completion_failed = False

    def start(self):
        pass

    def stop(self):
        with self.lock:
            if self.cancelled is not None:
                self.cancelled.set()

    def get_tool(self):
        motion_actions = list(MOTION_ACTION_PARAMS)
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "description": "Helios 头部动作：点头、摇头、左右观察、回正和取消",
            "configSchema": {
                "type": "object",
                "properties": {
                    "head_control": {
                        "type": "string", "scope": "shared", "x-sensitive": True,
                        "title": "头部控制",
                        "oneOf": [{"const": "disabled", "title": "关闭"},
                                  {"const": "enabled", "title": "启用 iNex 头部控制"}],
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": [*motion_actions, "cancel"], "default": "nod"},
                    "confirm_motion": {"type": "boolean", "const": True,
                                       "description": "确认头部周围安全，允许头部上电和运动后填写 true"},
                    "cycles": {"type": "integer", "minimum": 1, "maximum": 5, "default": 2,
                               "description": "动作次数"},
                    "speed": {"type": "number", "minimum": HEAD_PTP_MIN_SPEED_DEG_S,
                              "maximum": HEAD_PTP_MAX_SPEED_DEG_S,
                              "default": HEAD_PTP_MAX_SPEED_DEG_S,
                              "description": (f"iNex 头部位置控制速度（度/秒），范围 "
                                              f"{HEAD_PTP_MIN_SPEED_DEG_S:g}–{HEAD_PTP_MAX_SPEED_DEG_S:g}。")},
                    "scan_hold": {"type": "number", "minimum": 0.2, "maximum": 3.0,
                                  "default": 1.0, "description": "左右观察每侧到位后停留的秒数"},
                    **{name: {"type": "number", "exclusiveMinimum": HEAD_TARGET_TOLERANCE_DEG,
                              "maximum": maximum,
                              "default": default,
                              "description": (f"{description}。大于 {HEAD_TARGET_TOLERANCE_DEG:g}，"
                                              f"最高 {maximum:g}，执行时检查本机软限位。")}
                       for name, default, maximum, description in AMPLITUDES.values()},
                },
                "allOf": [{"if": {"properties": {"action": {"enum": motion_actions}}},
                           "then": {"required": ["confirm_motion"]}}],
                "x-is-dangerous": True,
                "x-completion": {"actions": motion_actions, "timeout": 65},
                "x-hooks": {
                    "on_interrupt_motion": {"action": "cancel"},
                    "on_interrupt_all": {"action": "cancel"},
                },
                "x-resource": "head",
                "x-action-params": {
                    **{action: {"params": [*params, "confirm_motion"], "required": ["confirm_motion"]}
                       for action, params in MOTION_ACTION_PARAMS.items()},
                    "cancel": {"params": []},
                },
            },
        }

    def dispatch(self, action, args):
        if action == "start":
            with self.lock:
                return {"state": "ready", "motion_enabled": self.motion_enabled}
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
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "cancel":
            self.stop()
            return {"state": "cancel_requested"}
        if action not in MOTION_ACTION_PARAMS:
            return {"error": "未知头部动作"}
        if args.get("confirm_motion") is not True:
            return {"error": "请确认头部周围安全，并传入 confirm_motion=true"}
        try:
            properties = self.get_tool()["inputSchema"]["properties"]
            values = {}
            for name in MOTION_ACTION_PARAMS[action]:
                spec = properties[name]
                value = args.get(name, spec["default"])
                exclusive_minimum = spec.get("exclusiveMinimum")
                if exclusive_minimum is not None:
                    minimum, lower_bound = exclusive_minimum, "大于"
                else:
                    minimum, lower_bound = spec["minimum"], "大于等于"
                maximum = spec["maximum"]
                if (type(value) not in (int, float) or
                        spec["type"] == "integer" and type(value) is not int or
                        not minimum <= value <= maximum or
                        exclusive_minimum is not None and value == minimum):
                    raise ValueError(f"{name} 必须{lower_bound} {minimum:g} 且小于等于 {maximum:g}"
                                     + ("，且为整数" if spec["type"] == "integer" else ""))
                values[name] = value
            waypoints = self.build_waypoints(action, values)
        except ValueError as exc:
            return {"error": str(exc)}

        speed = values["speed"]
        result = {
            "targets_deg": [target for target, _ in waypoints],
            "speed_deg_s": speed,
        }
        action_id = f"head_gesture_{uuid4().hex}"
        with self.lock:
            if not self.motion_enabled:
                return {"error": "请在 Motus 卡片设置中启用 iNex 头部控制"}
            if self.completion_failed:
                return {"error": "上次动作回执未获 Core 确认，请检查 Core 连接并重启驱动"}
            if self.cancelled is not None:
                return {"error": "Head action already running"}
            cancelled = threading.Event()
            worker = threading.Thread(
                target=self.run_action, args=(action_id, waypoints, speed, result, cancelled),
                name="helios-head-gesture", daemon=True,
            )
            self.cancelled = cancelled
            try:
                worker.start()
            except RuntimeError:
                self.cancelled = None
                return {"error": "Could not start head action worker"}
        return {"state": "running", "action_id": action_id, **result}

    def run_action(self, action_id, waypoints, speed, result, cancelled):
        try:
            asyncio.run(self.execute(waypoints, speed, cancelled))
            status = "completed"
        except HeadMotionCancelled:
            status = "cancelled"
        except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError, ValueError,
                RuntimeError, TypeError, KeyError) as exc:
            status = "error"
            result = {"error": str(exc) or type(exc).__name__, **result}
        except Exception as exc:
            status = "error"
            result = {"error": type(exc).__name__, **result}
        if status == "error":
            reason = scrub(result["error"]).replace("\r", " ").replace("\n", " ")[:240]
            print(f"[head_gesture] {action_id} failed: {reason}", flush=True)
        completion_failed = False
        try:
            asyncio.run(notify_completion(action_id, status, {"state": status, **result}))
        except (aiohttp.ClientError, asyncio.TimeoutError, OSError, ValueError, RuntimeError) as exc:
            completion_failed = True
            reason = scrub(str(exc)).replace("\r", " ").replace("\n", " ")[:180]
            print(f"[head_gesture] completion callback failed for {action_id}: "
                  f"{type(exc).__name__}: {reason}", flush=True)
        finally:
            with self.lock:
                self.completion_failed = completion_failed
                self.cancelled = None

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
        endpoint = urlsplit(self.url)
        if (endpoint.scheme not in ("ws", "wss") or
                endpoint.hostname not in ("localhost", "127.0.0.1", "::1")):
            raise ValueError("iNexus SDK 必须与 iNex 控制权服务部署在同一台 Helios 上")
        async with InexSdk() as sdk, aiohttp.ClientSession() as client:
            socket = await asyncio.wait_for(client.ws_connect(self.url), 5)
            async with socket:
                session = InexHeadSession(socket, cancelled, sdk)
                owned = False
                try:
                    await session.acquire_control()
                    owned = True
                    limits = await session.head_limits_deg()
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
                    current = session.positions()["head"]
                    if any(not low - HEAD_TARGET_TOLERANCE_DEG <= value <= high + HEAD_TARGET_TOLERANCE_DEG
                           for value, (low, high) in zip(current, limits)):
                        raise RuntimeError("Current head pose is outside the allowed start range")
                    planned_seconds = 0.0
                    needs_motion = False
                    for target, hold in waypoints:
                        for axis, value, (low, high) in zip(("偏航", "俯仰"), target, limits):
                            if not low <= value <= high:
                                raise ValueError(f"头部{axis}目标 {value:g}° 超出允许范围 [{low:g}, {high:g}]°")
                        distance = max(abs(a - b) for a, b in zip(current, target))
                        needs_motion |= distance > HEAD_TARGET_TOLERANCE_DEG
                        planned_seconds += distance / speed_deg_s + 0.8 + hold
                        current = target
                    if not needs_motion:
                        return
                    remaining = sequence_deadline - time.monotonic()
                    if planned_seconds > remaining:
                        raise ValueError("预计动作时间过长，请减少次数、幅度或停留时间")
                    speed_scale = speed_deg_s / HEAD_PTP_MAX_SPEED_DEG_S
                    await session.ensure_head_power()
                    remaining = sequence_deadline - time.monotonic()
                    if planned_seconds > remaining:
                        raise ValueError("等待头部上电后剩余时间不足，请缩短动作")

                    async def run_waypoints():
                        for target, hold in waypoints:
                            await session.move(list(target), speed=speed_scale)
                            if hold:
                                await session.heartbeat(False)
                                await session.dwell(hold)

                    # Leave time for stop and release before the normal Core call deadline.
                    try:
                        await asyncio.wait_for(run_waypoints(), remaining)
                    except asyncio.TimeoutError as exc:
                        if str(exc):
                            raise
                        raise TimeoutError("头部动作等待超时，已终止本次序列") from exc
                finally:
                    if owned:
                        if session.motion_requested:
                            try:
                                await sdk.halt_head()
                            except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError,
                                    RuntimeError, TypeError):
                                try:
                                    await session.rpc("robot/stop_motion", {})
                                except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError,
                                        RuntimeError, TypeError):
                                    pass
                        try:
                            await session.rpc("session/heartbeat", {"hold": False})
                        except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError,
                                RuntimeError, TypeError):
                            pass
                        finally:
                            try:
                                await session.rpc("session/release", {})
                            except (aiohttp.ClientError, asyncio.TimeoutError, TimeoutError,
                                    RuntimeError, TypeError):
                                pass
