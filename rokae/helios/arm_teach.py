"""Motus single-arm drag teaching and named waypoint playback."""

import asyncio
import json
import math
import os
import ssl
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

import aiohttp

from common.vendor_runtime import action_schema, tool
from .feedback import validate_url
from .teach_inex import PART, PLAY_TIMEOUT, connection, preview
from .teach_store import TeachStore, label


ACTIONS = {
    "status": ([], "查看拖动、回放进度和最近一次结果"),
    "list": (["side"], "列出选定手臂的点位和序列"),
    "begin_drag": (["side", "confirm"], "将已上电且静止的选定手臂切入手动拖动"),
    "end_drag": ([], "结束本卡开启的拖动，恢复关节位置模式"),
    "record_point": (["side", "name"], "记录选定手臂当前实测七轴位置"),
    "save_sequence": (["side", "name", "point_names"], "按给定点名顺序保存序列，同名序列更新"),
    "preview": (["side", "kind", "name"], "查看各点七轴目标、相对当前角度差和软限位余量"),
    "play": (["side", "kind", "name", "speed_pct", "blend_deg", "confirm"], "一次回放一个点或整个序列"),
    "stop_motion": ([], "停止本卡的回放或结束本卡的拖动"),
    "delete": (["side", "kind", "name"], "删除点位或序列"),
}


def number(value, minimum, maximum, key):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(f"{key} 数值超出范围")
    return float(value)


def core_tls_context(endpoint):
    core = urlsplit(endpoint)
    if core.scheme != "https" or not core.hostname:
        raise ValueError("AGENT_CORE_URL 必须是 HTTPS 地址")
    cert = os.environ.get("AGENT_CORE_CA_CERT", "/opt/helios-core-cert.pem")
    context = ssl.create_default_context(cafile=cert)
    if core.hostname in ("localhost", "127.0.0.1", "::1"):
        # The mounted Core certificate has CN=phanthy-motus and no loopback SAN.
        context.check_hostname = False
    return context


async def notify_core(result, endpoint, context):
    payload = {"tool": "arm_teach", "action_id": result["action_id"], "status": result["state"],
               "result": result, "ts": time.time()}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=3)) as client:
        for attempt in range(3):
            try:
                async with client.post(endpoint + "/api/acp/complete", json=payload, ssl=context,
                                       allow_redirects=False) as reply:
                    reply.raise_for_status()
                    if 300 <= reply.status < 400:
                        raise RuntimeError(f"ACP 回调地址返回重定向 HTTP {reply.status}")
                    return
            except (aiohttp.ClientError, asyncio.TimeoutError):
                if attempt == 2:
                    raise
                await asyncio.sleep(0.3)


class ArmTeach:
    PREFIX = "arm_teach"

    def __init__(self, config, *, connect=connection, store_path=None, completion=None):
        self.url = validate_url(os.getenv("HELIOS_STATE_URL", config["state_url"]))
        self.connect = connect
        self.store = TeachStore(store_path or os.getenv("HELIOS_TEACH_DB", "/var/lib/helios-teach/points.db"))
        self.completion = completion
        self.lock = threading.Lock()
        self.thread = None
        self.cancelled = threading.Event()
        self.result = {"state": "idle"}

    def get_tool(self):
        props = {
            "side": {"type": "string", "enum": ["left", "right"], "description": "选择单臂"},
            "confirm": {"type": "boolean", "enum": [False, True], "default": False,
                        "description": "确认本次进入单臂拖动或开始回放"},
            "kind": {"type": "string", "enum": ["point", "sequence"], "default": "point"},
            "name": {"type": "string", "description": "点位或序列名称"},
            "point_names": {"type": "string", "description": "有序点名 JSON 数组，如 [\"P1\",\"P2\",\"P1\"]"},
            "speed_pct": {"type": "number", "minimum": 1, "maximum": 100, "default": 5, "description": "原厂速度比例（%）"},
            "blend_deg": {"type": "number", "minimum": 0, "default": 0, "description": "中间点圆滑角度（°），0 为逐点到位"},
        }
        schema = action_schema(ACTIONS, props)
        for action, (params, _) in ACTIONS.items():
            schema["x-action-params"][action]["required"] = [p for p in params if p not in ("speed_pct", "blend_deg")]
        schema.update({"x-completion": {"actions": ["play"], "timeout": PLAY_TIMEOUT + 30},
                       "x-resource": "arm", "x-is-dangerous": True, "x-hooks": {
                           "on_interrupt_motion": {"action": "stop_motion"}, "on_interrupt_all": {"action": "stop_motion"}}})
        return tool(self.PREFIX, "actuator", "Helios 单臂拖动示教、实测点位记录、预览和有序回放。", schema)

    def start(self):
        pass

    def stop(self):
        self.end()

    def status(self):
        with self.lock:
            if self.thread is None and "operation" in self.result:
                return {"state": "idle", "last_operation": dict(self.result)}
            return dict(self.result)

    async def sample(self, side):
        async with self.connect(self.url, side) as session:
            return await session.snapshot()

    def end(self, drag_only=False):
        with self.lock:
            thread = self.thread
            if thread is None:
                return {"state": "idle", "message": "本卡当前没有活动示教会话"}
            operation_result = self.result
            if drag_only and self.result.get("operation") != "begin_drag":
                raise ValueError("当前会话不是拖动，请使用 stop_motion")
            self.cancelled.set()
        thread.join(timeout=12)
        with self.lock:
            if self.thread is thread:
                raise RuntimeError("停止请求尚未确认，请检查 iNex HMI")
            return dict(operation_result)

    def launch(self, operation, side, points, speed, blend):
        callback = self.completion
        if operation == "play" and callback is None:
            endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
            context = core_tls_context(endpoint)
            async def callback(result):
                await notify_core(result, endpoint, context)
        ready = threading.Event()
        with self.lock:
            if self.thread is not None:
                raise RuntimeError("已有示教会话，请先结束拖动或停止回放")
            self.cancelled = threading.Event()
            self.result = {"side": side, "state": "starting", "operation": operation}
            if operation == "play":
                self.result["action_id"] = "helios-teach-" + uuid4().hex
            operation_result = self.result
            accepted = dict(operation_result)
            self.thread = threading.Thread(target=self.run, args=(operation, side, points, speed, blend, ready, callback),
                                           name="helios-arm-teach", daemon=True)
            self.thread.start()
        if operation == "play":
            return accepted
        if not ready.wait(12):
            self.end(drag_only=True)
            raise RuntimeError("开启拖动超时；请在 HMI 核对实际模式")
        with self.lock:
            return dict(operation_result)

    def run(self, operation, side, points, speed, blend, ready, callback):
        def report(state, **fields):
            with self.lock:
                self.result.update(state=state, **fields)
            ready.set()
        try:
            result = asyncio.run(self.control(operation, side, points, speed, blend, report))
        except Exception as exc:
            result = {"state": "error", "message": str(exc) or type(exc).__name__}
        with self.lock:
            self.result.update(result)
            final = dict(self.result)
            self.thread = None
        ready.set()
        if operation == "play":
            try:
                asyncio.run(callback(final))
            except Exception as exc:
                print(f"[arm_teach] ACP {final['action_id']}: {exc}", flush=True)

    async def control(self, operation, side, points, speed, blend, report):
        async with self.connect(self.url, side) as session:
            drag_requested = path_requested = False
            try:
                await session.acquire()
                if self.cancelled.is_set():
                    return {"state": "cancelled"}
                if operation == "begin_drag":
                    drag_requested = True
                    await session.profile(5)
                    report("dragging")
                    while not self.cancelled.is_set():
                        await session.refresh()
                        session.motor_ready()
                        await asyncio.sleep(0.12)
                    return {"state": "drag_ended"}

                checked = preview(await session.snapshot(), points)
                if not all(p["within_limits"] for p in checked["points"]):
                    raise ValueError("目标超出当前软限位，请预览并重新示教")
                limits = await session.rpc("robot/plan_limits", {})
                if len(points) > limits["max_waypoints"]:
                    raise ValueError(f"路点数超过原厂上限 {limits['max_waypoints']}")
                session.idle()
                if self.cancelled.is_set():
                    return {"state": "cancelled"}
                max_delta = max(abs(d) for p in checked["points"] for d in p["delta_deg"])
                if max_delta <= 0.0001:
                    return {"state": "completed", "already_at_target": True, "max_error_deg": max_delta}
                await session.profile(1)
                waypoints = [{"joints": p["joints_deg"], "blend_deg": blend if i < len(points)-1 else 0}
                             for i, p in enumerate(points)]
                await session.rpc("robot/load_joint_waypoints", {"part": session.part, "speed_scale": speed / 100,
                                                                 "waypoints": waypoints})
                if self.cancelled.is_set():
                    return {"state": "cancelled"}
                path_requested = True
                started = time.monotonic()
                await session.rpc("robot/start_joint_waypoint_path", {"part": session.part, "loop": 0})
                report("playing")
                result = await session.monitor_path(points, self.cancelled, report, started)
                if result["state"] == "completed":
                    path_requested = False
                return result
            finally:
                try:
                    if (drag_requested or path_requested) and not session.owned:
                        raise RuntimeError("操控权已转移，请现场确认停止及拖动模式")
                    if path_requested:
                        await session.halt()
                    if drag_requested:
                        await session.profile(1)
                except Exception as exc:
                    raise RuntimeError(f"未确认退出拖动或停止，请在 iNex HMI 核对：{exc}") from exc
                finally:
                    if session.owned:
                        await session.rpc("session/release", {})

    def dispatch(self, action, args):
        if action in ("arm_teach", "info"):
            return self.get_tool()
        if action == "start":
            return {"state": "ready"}
        if action == "config":
            return {"state": "configured"}
        if action == "status":
            return self.status()
        if action in ("end_drag", "stop_motion", "stop"):
            return self.end(drag_only=action == "end_drag")
        if action not in ACTIONS:
            raise ValueError(f"未知示教动作 {action}")
        if action in ("begin_drag", "play") and args.get("confirm") is not True:
            raise ValueError(f"{action} 需要显式确认 confirm=true")
        side = args.get("side")
        if side not in PART:
            raise ValueError("请选择 left 或 right")
        if action == "list":
            return self.store.list(side)
        if action == "begin_drag":
            return self.launch(action, side, [], 0, 0)
        name = label(args.get("name"))
        kind = args.get("kind", "point")
        if action == "record_point":
            with self.lock:
                session = self.result
                if self.thread and (session.get("state") != "dragging" or session.get("side") != side):
                    raise ValueError("只能在观察或选定手臂拖动期间记录点位")
            angles = asyncio.run(self.sample(side))["joints_deg"]
            with self.lock:
                if session is not self.result or (self.thread and self.cancelled.is_set()):
                    raise ValueError("取样期间示教会话发生变化，请重新记录")
                return self.store.record(side, name, angles)
        if action == "save_sequence":
            names = args.get("point_names")
            if isinstance(names, str):
                names = json.loads(names)
            if not isinstance(names, list):
                raise ValueError('point_names 应为点名数组，如 ["P1","P2"]')
            return self.store.save_sequence(side, name, [label(p) for p in names])
        if action == "delete":
            return self.store.delete(side, kind, name)
        points = self.store.get(side, kind, name)
        if action == "preview":
            return preview(asyncio.run(self.sample(side)), points)
        speed = number(args.get("speed_pct", 5), 1, 100, "speed_pct")
        blend = number(args.get("blend_deg", 0), 0, math.inf, "blend_deg")
        return self.launch("play", side, points, speed, blend)
