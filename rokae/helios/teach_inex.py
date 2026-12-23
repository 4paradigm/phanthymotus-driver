"""Single-arm teaching over the installed iNex HMI WebSocket."""

import asyncio
from contextlib import asynccontextmanager, suppress
import math
import time

import aiohttp

from .feedback import parse_state
from .teach_tracking import SCOPE, ServoTracking

PART = {"left": 1, "right": 2}
SYSTEM = "robot/system_status"
PLAN = "plan/status"
ESTOP = "safety/estop_status"
JOINT = "joint/state"
TOPICS = (SYSTEM, PLAN, ESTOP, JOINT)
PLAY_TIMEOUT = 300


@asynccontextmanager
async def connection(url, side):
    async with aiohttp.ClientSession() as client:
        socket = await asyncio.wait_for(client.ws_connect(url), 3)
        async with socket:
            session = TeachSession(socket, side)
            await socket.send_json({"jsonrpc": "2.0", "method": "subscribe", "params": list(TOPICS)})
            await session.wait_for(set(TOPICS))
            yield session


class TeachSession:
    def __init__(self, socket, side):
        self.socket = socket
        self.side = side
        self.part = PART[side]
        self.group = side + "_arm"
        self.serial = 0
        self.state = {}
        self.received = {}
        self.owned = False
        self.waypoint_motion_at = 0.0
        self.tracking = None

    async def receive(self, timeout):
        msg = await self.socket.receive_json(timeout=max(0.001, timeout))
        method = msg.get("method")
        if method in TOPICS:
            self.state[method] = msg["params"]
            self.received[method] = time.monotonic()
            if method == PLAN:
                planner = self.state[PLAN].get(self.group, {})
                if planner.get("plan_mode") == 3 and planner.get("planner_state") in (1, 2):
                    self.waypoint_motion_at = self.received[method]
        elif method == SCOPE and self.tracking is not None:
            self.tracking.ingest(msg["params"].get("events"), time.monotonic())
        elif method == "session/control" and self.owned and msg.get("params", {}).get("mine") is False:
            self.owned = False
            raise RuntimeError("iNex 操控权已转移，请在 HMI 核对手臂状态")
        return msg

    async def enable_servo_tracking(self):
        # t_us is iNex monotonic time. Socket peers on different hosts do not
        # share the publisher's clock; refuse timed replay before approaching.
        if self.socket.get_extra_info("peername")[0] != self.socket.get_extra_info("sockname")[0]:
            raise RuntimeError("按时间回放需要 Driver 与 iNex 共用机身单调时钟")
        catalog = await self.rpc("diagnostic/list_channels", {})
        active = await self.rpc("diagnostic/get_status", {})
        self.tracking = ServoTracking(self.side, catalog["channels"], active["active_ids"])
        await self.socket.send_json({"jsonrpc": "2.0", "method": "subscribe",
                                     "params": [*TOPICS, SCOPE]})
        deadline = time.monotonic() + 3
        while not all(self.tracking.times) and not self.tracking.error:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                await self.receive(remaining)
            except asyncio.TimeoutError:
                break
        self.tracking.position(time.monotonic())
        return self.tracking

    @asynccontextmanager
    async def servo_feedback(self):
        """The monitor owns the WebSocket until shutdown. The SDK loop only reads cached feedback."""
        async def monitor():
            while True:
                await self.refresh()
                self.motor_ready()
                if self.state[PLAN][self.group].get("planner_state") == 4:
                    raise RuntimeError("ServoJ 规划器报告故障")

        reader = asyncio.create_task(monitor())

        def read_cached(now):
            if reader.done():
                reader.result()
            if any(now - self.received[topic] > 1 for topic in TOPICS):
                raise TimeoutError("iNex 反馈更新中断")
            sample_at, measured = self.tracking.position(now)
            return sample_at, measured, self.state[PLAN][self.group].get("plan_mode") == 4

        try:
            yield read_cached
        finally:
            self.tracking = None
            reader.cancel()
            with suppress(asyncio.CancelledError):
                await reader

    async def wait_for(self, topics, since=0, timeout=3):
        deadline = time.monotonic() + timeout
        while any(t not in self.state or self.received[t] < since for t in topics):
            if time.monotonic() >= deadline:
                raise TimeoutError("等待 iNex 新鲜状态超时")
            await self.receive(deadline - time.monotonic())

    async def rpc(self, method, params):
        self.serial += 1
        req_id = self.serial
        await self.socket.send_json({"jsonrpc": "2.0", "method": method, "params": params, "id": req_id})
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            msg = await self.receive(deadline - time.monotonic())
            if msg.get("id") != req_id:
                continue
            if msg.get("error") is not None:
                raise RuntimeError(f"{method}: {msg['error']}")
            reply = msg.get("result")
            if not isinstance(reply, dict) or any(reply.get(k, 0) != 0 for k in ("status", "reject_reason", "error_code")):
                raise RuntimeError(f"{method}: {reply}")
            return reply
        raise TimeoutError(f"{method} 应答超时")

    def angles(self):
        joints = parse_state({"method": JOINT, "params": self.state[JOINT]})
        return [math.degrees(j["q"]) for j in joints if j["name"].startswith(self.side + "_joint_")]

    async def snapshot(self):
        limits = await self.rpc("robot/get_soft_limits", {"part": self.part})
        low, high = limits["q_min_deg"], limits["q_max_deg"]
        if limits.get("n") != 7 or any(len(v) != 7 or not all(math.isfinite(x) for x in v) for v in (low, high)):
            raise RuntimeError("原厂七轴软限位无效")
        await self.wait_for({JOINT}, since=time.monotonic())
        return {"side": self.side, "joints_deg": self.angles(), "min_deg": low, "max_deg": high}

    def motor_ready(self):
        sys = self.state[SYSTEM]
        if self.state[ESTOP].get("estop_active") != 0 or sys.get("state") not in (1, 2):
            raise RuntimeError("请在原厂 HMI 确认已上电、急停已解除且无故障")
        if not (sys.get("powered_mask", 0) & (1 << (self.part - 1))):
            raise RuntimeError("所选手臂未上电")

    def idle(self):
        self.motor_ready()
        if self.state[SYSTEM]["state"] != 1 or self.state[PLAN].get("global_active") != 0:
            raise RuntimeError("请等待原厂规划器及机器人静止")

    async def acquire(self):
        self.idle()
        rep = await self.rpc("session/acquire", {"name": "Motus Helios Arm Teach", "force": False})
        if rep.get("mine") is not True:
            raise RuntimeError("iNex 操控权已被占用")
        self.owned = True
        await self.wait_for(set(TOPICS), since=time.monotonic())
        self.idle()

    async def profile(self, value):
        await self.rpc("robot/set_motion_profile", {"part": self.part, "profile": value})

    async def refresh(self):
        heartbeat = await self.rpc("session/heartbeat", {})
        if heartbeat.get("mine") is False:
            self.owned = False
            raise RuntimeError("iNex 操控权已转移，请在 HMI 核对手臂状态")
        await self.wait_for(set(TOPICS), since=time.monotonic(), timeout=1.5)

    @asynccontextmanager
    async def drag_mode(self):
        try:
            await self.profile(5)
            yield
        finally:
            if not self.owned:
                raise RuntimeError("操控权已转移，请在 HMI 确认已退出拖动")
            await self.profile(1)

    async def move_path(self, points, speed, blend, cancelled, report, phase="playing", *, timeout=PLAY_TIMEOUT):
        checked = preview(await self.snapshot(), points)
        if not all(p["within_limits"] for p in checked["points"]):
            raise ValueError("目标超出当前软限位，请预览并重新示教")
        limits = await self.rpc("robot/plan_limits", {})
        if len(points) > limits["max_waypoints"]:
            raise ValueError(f"路点数超过原厂上限 {limits['max_waypoints']}")
        self.idle()
        if cancelled.is_set():
            return {"state": "cancelled"}
        delta = max(abs(d) for p in checked["points"] for d in p["delta_deg"])
        if delta <= 0.0001:
            return {"state": "completed", "already_at_target": True, "max_error_deg": delta}
        await self.profile(1)
        waypoints = [{"joints": p["joints_deg"], "blend_deg": blend if i < len(points)-1 else 0}
                     for i, p in enumerate(points)]
        await self.rpc("robot/load_joint_waypoints", {"part": self.part, "speed_scale": speed / 100,
                                                      "waypoints": waypoints})
        if cancelled.is_set():
            return {"state": "cancelled"}
        started = time.monotonic()
        finished = False
        try:
            await self.rpc("robot/start_joint_waypoint_path", {"part": self.part, "loop": 0})
            report(phase)
            result = await self.monitor_path(points, cancelled, report, started, phase, timeout)
            finished = result["state"] == "completed"
            return result
        finally:
            if not finished:
                if not self.owned:
                    raise RuntimeError("操控权已转移，请在 HMI 确认轨迹已停止")
                await self.halt()

    async def monitor_path(self, points, cancelled, report, started, phase, timeout):
        target = points[-1]["joints_deg"]
        while not cancelled.is_set():
            await self.refresh()
            self.motor_ready()
            planner = self.state[PLAN][self.group]
            state = planner.get("planner_state")
            if state == 4:
                raise RuntimeError(f"单臂轨迹规划故障 {planner.get('last_fault')}")
            if planner.get("plan_mode") == 3 and state in (1, 2):
                idx = planner.get("waypoint_idx")
                if isinstance(idx, int) and 0 <= idx < len(points):
                    report(phase, waypoint=points[idx]["name"], waypoint_index=idx)
            if state in (0, 3) and self.state[PLAN].get("global_active") == 0:
                error = max(abs(q - t) for q, t in zip(self.angles(), target))
                seen_running = self.waypoint_motion_at >= started
                if seen_running and error <= 0.5:
                    return {"state": "completed", "max_error_deg": error}
                if seen_running or time.monotonic() - started > 3:
                    raise RuntimeError(f"未确认完整轨迹到点，末点最大误差 {error:.3f}°")
            if time.monotonic() - started > timeout:
                raise TimeoutError("单臂轨迹超时")
            await asyncio.sleep(0.08)
        return {"state": "cancelled"}

    async def halt(self):
        await self.rpc("robot/halt", {"part": self.part, "brake_level": 0})
        await self.wait_stopped()

    async def wait_stopped(self):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            await self.wait_for({PLAN, JOINT}, since=time.monotonic())
            if self.state[PLAN][self.group].get("planner_state") in (0, 3):
                return
        raise TimeoutError("尚未确认规划器停止，请现场核对")


def preview(snapshot, points):
    result = []
    for point in points:
        target = point["joints_deg"]
        margins = [min(q - lo, hi - q) for q, lo, hi in zip(target, snapshot["min_deg"], snapshot["max_deg"])]
        result.append({**point, "delta_deg": [q - now for q, now in zip(target, snapshot["joints_deg"])],
                       "limit_margin_deg": margins, "within_limits": all(v >= 0 for v in margins)})
    return {**snapshot, "points": result}
