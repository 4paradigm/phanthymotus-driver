"""Motus single-arm drag teaching and named waypoint playback."""

import asyncio
from concurrent.futures import Future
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
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not minimum <= value <= maximum or not math.isfinite(value):
        raise ValueError(f"{key} 数值超出范围")
    return float(value)


def core_tls_context(endpoint):
    core = urlsplit(endpoint)
    if core.scheme != "https" or not core.hostname:
        raise ValueError("AGENT_CORE_URL 必须是 HTTPS 地址")
    cert = os.environ.get("AGENT_CORE_CA_CERT", "/run/helios-core-ca/cert.pem")
    context = ssl.create_default_context(cafile=cert)
    # Core uses its mounted self-signed certificate across deployment aliases.
    # Keep CERT_REQUIRED with that trust file; its CN does not identify the URL host.
    context.check_hostname = False
    return context


async def notify_core(result, endpoint, context, tool_name="point2point_teach"):
    payload = {"tool": tool_name, "action_id": result["action_id"], "status": result["state"],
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


class AcceptedTeachAction(str):
    """Only the admission reply carries this marker; status and ACP use a plain ID."""

    response_mark = "helios_teach_admitted"

    def __new__(cls, tool_name):
        action = super().__new__(cls, "helios-teach-" + uuid4().hex)
        action.tool_name = tool_name
        action.written = Future()
        return action


class TeachingCard:
    """Own one motion session and share the robot lease with the other teaching card."""

    ASYNC_ACTIONS = ("play",)
    CANCEL_ACTION = "stop_motion"
    IDLE_CANCEL_MESSAGE = "本卡当前没有活动示教会话"

    def __init__(self, config, *, connect=connection, store_path=None, completion=None, motion_gate=None):
        self.url = validate_url(os.getenv("HELIOS_STATE_URL", config["state_url"]))
        self.connect = connect
        self.store = TeachStore(store_path or os.getenv("HELIOS_TEACH_DB") or "/var/lib/helios-teach/points.db")
        self.completion = completion
        self.motion_gate = motion_gate if motion_gate is not None else threading.Lock()
        self.save_recording = False
        self.lock = threading.Lock()
        self.thread = None
        self.cancelled = threading.Event()
        self.result = {"state": "idle"}

    def start(self):
        pass

    def stop(self):
        self.end()

    def status(self):
        with self.lock:
            if self.thread is None and self.result["state"] != "paused" and "operation" in self.result:
                return {"state": "idle", "last_operation": dict(self.result)}
            return dict(self.result)

    async def sample(self, side):
        async with self.connect(self.url, side) as session:
            return await session.snapshot()

    def end(self, expected=None, save=False):
        with self.lock:
            thread = self.thread
            if thread is None:
                if self.result["state"] == "paused" and expected is None:
                    self.result.update(state="cancelled")
                    self.motion_gate.release()
                    return dict(self.result)
                return {"state": "idle", "message": self.IDLE_CANCEL_MESSAGE}
            operation_result = self.result
            if expected and self.result.get("operation") != expected:
                raise ValueError("当前操作类型不匹配，请使用 stop_motion")
            if not self.cancelled.is_set() or not save:
                self.save_recording = save
            self.cancelled.set()
        thread.join(timeout=12)
        with self.lock:
            if self.thread is thread:
                raise RuntimeError("停止请求尚未确认，请检查 iNex HMI")
            return dict(operation_result)

    def response_sent(self, action_id):
        if isinstance(action_id, AcceptedTeachAction) and action_id.tool_name == self.PREFIX:
            if not action_id.written.done():
                action_id.written.set_result(None)

    def launch(self, operation, side, perform, *, resume_id=None, source=None):
        asynchronous = operation in self.ASYNC_ACTIONS
        callback = self.completion
        if asynchronous and callback is None:
            endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
            context = core_tls_context(endpoint)
            async def callback(result):
                await notify_core(result, endpoint, context, self.PREFIX)
        ready = threading.Event()
        with self.lock:
            if operation == "resume":
                if self.thread is not None or self.result["state"] != "paused" or self.result["action_id"] != resume_id:
                    raise RuntimeError("当前没有可继续的暂停回放")
            elif self.thread is not None or not self.motion_gate.acquire(blocking=False):
                raise RuntimeError("已有手臂动作或示教会话，请先结束当前操作")
            self.save_recording = False
            self.cancelled = threading.Event()
            self.result = {"side": side, "state": "starting", "operation": operation}
            if source is not None:
                self.result["source"] = source
            operation_result = self.result
            accepted = dict(operation_result)
            admission = None
            if asynchronous:
                admission = AcceptedTeachAction(self.PREFIX)
                operation_result["action_id"] = str(admission)
                accepted["action_id"] = admission
            self.thread = threading.Thread(target=self.run, args=(side, perform, ready, callback, admission),
                                           name=self.PREFIX, daemon=True)
            try:
                self.thread.start()
            except RuntimeError:
                self.thread = None
                self.result["state"] = "error"
                self.motion_gate.release()
                raise
        if asynchronous:
            return accepted
        if not ready.wait(12):
            self.end(expected=operation)
            raise RuntimeError("开启示教会话超时；请在 HMI 核对实际模式")
        with self.lock:
            return dict(operation_result)

    def run(self, side, perform, ready, callback, admission):
        def report(state, **fields):
            with self.lock:
                if state != self.result["state"]:
                    self.result.pop("waypoint", None)
                    self.result.pop("waypoint_index", None)
                self.result.update(state=state, **fields)
            ready.set()
        try:
            result = asyncio.run(self.with_control(side, perform, report))
        except Exception as exc:
            result = {"state": "error", "message": str(exc) or type(exc).__name__}
        with self.lock:
            self.result.update(result)
            final = dict(self.result)
            self.thread = None
            if final["state"] == "paused" and self.cancelled.is_set():
                self.result["state"] = final["state"] = "cancelled"
            if final["state"] != "paused":
                self.motion_gate.release()
        ready.set()
        if admission is not None:
            def deliver(_written):
                payload = dict(final, state="cancelled", reason="paused") if final["state"] == "paused" else final
                try:
                    asyncio.run(callback(payload))
                except Exception as exc:
                    print(f"[{self.PREFIX}] ACP {final['action_id']}: {exc}", flush=True)

            # If the worker finished first, the handler delivers this result after its reply.
            admission.written.add_done_callback(deliver)

    async def with_control(self, side, perform, report):
        async with self.connect(self.url, side) as session:
            try:
                await session.acquire()
                if self.cancelled.is_set():
                    return {"state": "cancelled"}
                return await perform(session, report)
            finally:
                if session.owned:
                    await session.rpc("session/release", {})

    @classmethod
    def schema(cls, actions, properties, optional=(), timeout=PLAY_TIMEOUT + 30):
        schema = action_schema(actions, properties)
        for action, (params, _) in actions.items():
            schema["x-action-params"][action]["required"] = [p for p in params if p not in optional]
        schema.update({"x-completion": {"actions": list(cls.ASYNC_ACTIONS), "timeout": timeout},
                       "x-resource": "arm", "x-is-dangerous": True, "x-hooks": {
                           "on_interrupt_motion": {"action": cls.CANCEL_ACTION},
                           "on_interrupt_all": {"action": cls.CANCEL_ACTION}}})
        return schema

    def _common_dispatch(self, action):
        if action in (self.PREFIX, "info"):
            return self.get_tool()
        if action in ("start", "config"):
            return {"state": "ready" if action == "start" else "configured"}
        if action == "status":
            return self.status()
        return None


class ArmTeach(TeachingCard):
    PREFIX = "point2point_teach"

    def get_tool(self):
        props = {
            "side": {"type": "string", "enum": list(PART), "description": "选择单臂"},
            "confirm": {"type": "boolean", "enum": [False, True], "default": False,
                        "description": "确认本次进入单臂拖动或开始回放"},
            "kind": {"type": "string", "enum": ["point", "sequence"], "default": "point"},
            "name": {"type": "string", "description": "点位或序列名称"},
            "point_names": {"type": "string", "description": "有序点名 JSON 数组，如 [\"P1\",\"P2\",\"P1\"]"},
            "speed_pct": {"type": "number", "minimum": 1, "maximum": 100, "default": 5, "description": "原厂速度比例（%）"},
            "blend_deg": {"type": "number", "minimum": 0, "default": 0, "description": "中间点圆滑角度（°），0 为逐点到位"},
        }
        schema = self.schema(ACTIONS, props, ("speed_pct", "blend_deg"))
        return tool(self.PREFIX, "actuator", "Helios 单臂拖动示教、实测点位记录、预览和有序回放。", schema)

    async def drag(self, session, report):
        async with session.drag_mode():
            report("dragging")
            while not self.cancelled.is_set():
                await session.refresh()
                session.motor_ready()
                await asyncio.sleep(0.12)
        return {"state": "drag_ended"}

    def dispatch(self, action, args):
        common = self._common_dispatch(action)
        if common is not None:
            return common
        if action in ("end_drag", "stop_motion", "stop"):
            return self.end(expected="begin_drag" if action == "end_drag" else None)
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
            return self.launch(action, side, self.drag)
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

        async def play(session, report):
            return await session.move_path(points, speed, blend, self.cancelled, report)

        return self.launch("play", side, play)
