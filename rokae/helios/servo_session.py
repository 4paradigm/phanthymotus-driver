"""Single-arm live ServoJ. One HMI lease and reader, one native SDK worker."""

import asyncio
from contextlib import AsyncExitStack, asynccontextmanager
import math
import time

from .joint_controller import LEASE_RELEASE_TIMEOUT_S, STATIONARY_SAMPLES
from .joint_move import STATIONARY_SPEED_DEG_S, finite
from .teach_inex import JOINT, PLAN, SYSTEM, TOPICS, connection
from .teach_servo import PERIOD, native_servo
from .teach_tracking import MAX_AGE_S


FEEDBACK_TIMEOUT_S = 0.25
SERVO_J = 4


class ServoSession:
    def __init__(self, hmi, limits, status):
        self.hmi, self.limits, self.status = hmi, limits, status
        self.renewed = 0.0
        self.armed = self.in_mode = False
        self.reader = self.pipe = None

    async def acquire(self):
        hmi = self.hmi
        hmi.idle()
        # If the acquire reply never arrives, ownership is unknown.
        self.status(lease_owned=None, release_confirmed=False)
        try:
            reply = await hmi.rpc("session/acquire", {"name": "Motus Helios Arm Servo", "force": False})
            if type(reply.get("mine")) is not bool:
                raise RuntimeError("iNex 未返回操控权归属")
        except Exception as error:
            # A lost ACK can leave an orphan lease. Never retry acquire or
            # continue to motion, even if this socket now owns the lease.
            try:
                mine = (await hmi.rpc("session/status", {})).get("mine")
                if mine is True:
                    hmi.owned = True
                    await self.release()
                elif mine is False:
                    self.status(lease_owned=False, release_confirmed=None)
            except Exception as cleanup:
                raise error from cleanup
            raise
        if not reply["mine"]:
            self.status(lease_owned=False, release_confirmed=None)
            raise RuntimeError("iNex 未授予操控权")
        hmi.owned = True
        self.status(lease_owned=True)

    async def release(self):
        if not self.hmi.owned:
            self.status(lease_owned=False)
            raise RuntimeError("iNex 操控权已丢失，请在 HMI 核对停机与交权")
        # session/control(mine=false) may arrive before the release ACK.
        self.hmi.owned = False
        self.status(lease_owned=None)
        await self.hmi.rpc("session/release", {}, timeout=LEASE_RELEASE_TIMEOUT_S)
        if (await self.hmi.rpc("session/status", {})).get("mine") is not False:
            raise RuntimeError("iNex 交权未确认")
        self.status(lease_owned=False, release_confirmed=True)

    async def refresh(self):
        heartbeat = await self.hmi.rpc("session/heartbeat", {})
        if heartbeat.get("mine") is False:
            self.hmi.owned = False
            raise RuntimeError("iNex 操控权已转移")
        if heartbeat.get("ok") is False:
            raise RuntimeError("iNex 心跳被拒绝")
        # Never count a cached frame as a fresh stationary sample, even if
        # two reads occur in the same clock tick.
        await self.hmi.wait_for(TOPICS, since=math.nextafter(time.monotonic(), math.inf), timeout=1.5)
        owner = await self.hmi.rpc("session/status", {})
        if owner.get("mine") is not True:
            if owner.get("mine") is False:
                self.hmi.owned = False
            raise RuntimeError("无法确认 iNex 操控权")
        self.renewed = time.monotonic()

    async def monitor(self):
        while True:
            await self.refresh()
            self.check_state(time.monotonic())

    def check_state(self, now):
        hmi = self.hmi
        if not hmi.owned or now - min(self.renewed, *hmi.received.values()) > FEEDBACK_TIMEOUT_S:
            raise TimeoutError("ServoJ 操控权或安全反馈超时")
        hmi.motor_ready()
        system, plan = hmi.state[SYSTEM], hmi.state[PLAN]
        mode = system.get("robot_mode")
        if (type(mode) is not int or mode not in (hmi.part - 1, 2, 3) or system.get("profile") != 1
                or type(system["powered_mask"]) is not int or not 0 <= system["powered_mask"] <= 15):
            raise RuntimeError("请在 iNex 选择对应手臂和关节位置档")
        for group in ("left_arm", "right_arm", "body", "head"):
            if group == hmi.group or (group == "head" and group not in plan and not system["powered_mask"] & 8):
                continue
            if plan.get(group, {}).get("planner_state") not in (0, 3):
                raise RuntimeError(f"iNex {group} 规划器未确认空闲")
        selected = plan[hmi.group]
        if selected.get("last_fault") != 0 or selected.get("planner_state") not in (0, 1, 3):
            raise RuntimeError("ServoJ 规划器异常")
        mode = selected.get("plan_mode")
        if not self.armed:
            hmi.idle()
            if mode != 0 or selected["planner_state"] not in (0, 3):
                raise RuntimeError("所选手臂未处于空闲模式")
        elif mode == SERVO_J:
            self.in_mode = True
        elif self.in_mode or mode != 0 or now >= self.switch_deadline:
            raise RuntimeError("未确认 ServoJ 模式或已意外退出")

    async def wait_still(self):
        # Distinct post-request joint frames, not repeated reads of one sample.
        stable = 0
        while stable < STATIONARY_SAMPLES:
            await self.refresh()
            state = self.hmi.state
            speed = state[JOINT]["vel"][self.hmi.group]
            stationary = (len(speed) == 7 and all(finite(v) and abs(math.degrees(v)) <= STATIONARY_SPEED_DEG_S
                                                  for v in speed))
            idle = (state[PLAN].get("global_active") == 0
                    and state[PLAN][self.hmi.group].get("planner_state") in (0, 3))
            stable = stable + 1 if stationary and idle else 0

    def check_limits(self, snapshot):
        if self.pipe.plan_modes != [SERVO_J, 0]:
            raise RuntimeError("iNex SDK 未提供与 HMI 匹配的 ServoJ 和空闲模式")
        for i in range(7):
            low, high = snapshot["min_deg"][i], snapshot["max_deg"][i]
            velocity = self.pipe.velocity_limits[i]
            if not (low <= math.degrees(self.limits["lower"][i]) + 1e-8
                    and high >= math.degrees(self.limits["upper"][i]) - 1e-8
                    and 0 < math.degrees(self.limits["max_velocity"][i]) <= velocity + 1e-8):
                raise RuntimeError(f"J{i+1} 控制描述超过 iNex 软限位或速度上限")

    async def prepare(self, url, stack):
        snapshot = await self.hmi.snapshot()
        await self.hmi.enable_servo_tracking()
        await self.confirm_still()
        self.reader = asyncio.create_task(self.monitor())
        self.pipe = await stack.enter_async_context(native_servo(url, self.hmi.part, snapshot))
        self.check_limits(snapshot)
        self.measured()
        return self

    def measured(self):
        if self.reader.done():
            self.reader.result()
        now = time.monotonic()
        self.check_state(now)
        stamp, angles = self.hmi.tracking.position(now)
        self.feedback_deadline = min(stamp + MAX_AGE_S,
                                     min(self.renewed, *self.hmi.received.values()) + FEEDBACK_TIMEOUT_S)
        measured = tuple(map(math.radians, angles))
        for i, q in enumerate(measured):
            if not self.limits["lower"][i] <= q <= self.limits["upper"][i]:
                raise RuntimeError(f"J{i+1} 编码器位置超出声明的关节范围")
        return measured

    async def send(self, values, deadline_ns, *, cancelled=None):
        async def issue(command):
            now = time.monotonic_ns()
            expiry = min(deadline_ns, int(self.feedback_deadline * 1e9))
            if command != "start":
                # A blocked worker must not play a delayed setpoint once it recovers.
                expiry = min(expiry, now + int(2 * PERIOD * 1e9))
            remaining = (expiry - now) / 1e9
            if remaining <= 0:
                raise TimeoutError("ServoJ 指令已过期")
            published = await self.pipe.command({"command": command, "deadline_ns": expiry},
                                                timeout=min(remaining, 0.2))
            if published is not None and published >= expiry:
                raise TimeoutError("ServoJ 发布回执超过指令截止时间")
            return published

        if cancelled is not None and cancelled.is_set():
            return None
        first = not self.armed
        if first:
            self.anchor = self.measured()
            if time.monotonic_ns() >= deadline_ns:
                raise TimeoutError("ServoJ 首帧已过期")
            self.status(stop_confirmed=False, mode_exit_confirmed=False)
            self.hmi.tracking.begin()
            self.armed = True
            self.switch_deadline = time.monotonic() + FEEDBACK_TIMEOUT_S
            await issue("start")
        self.measured()
        if cancelled is not None and cancelled.is_set():
            return None
        # Until HMI observes the mode switch, only hold the measured entry pose.
        target = tuple(values) if self.in_mode and not first else self.anchor
        degrees = list(map(math.degrees, target))
        published = await issue(degrees)
        self.hmi.tracking.sent(published, degrees)
        return target

    async def stop(self):
        hmi = self.hmi
        if not hmi.owned:
            await self.pipe.command("disown")
            return
        try:
            await self.pipe.command("halt", timeout=FEEDBACK_TIMEOUT_S)
        except Exception:
            # The worker may be dead or its ACK lost. Use the independent HMI path.
            await hmi.rpc("robot/halt", {"part": hmi.part, "brake_level": 0})
        await self.confirm_still()
        self.status(stop_confirmed=True)
        if hmi.state[PLAN][hmi.group]["plan_mode"] == SERVO_J:
            await self.pipe.command("idle")
        try:
            await asyncio.wait_for(self.confirm_idle(), 1.5)
        except asyncio.TimeoutError as exc:
            raise TimeoutError("ServoJ 退档未确认") from exc
        self.status(mode_exit_confirmed=True)

    async def confirm_still(self):
        try:
            await asyncio.wait_for(self.wait_still(), 4)
        except asyncio.TimeoutError as exc:
            raise TimeoutError("未确认 iNex 规划器和所选手臂停稳") from exc

    async def confirm_idle(self):
        stable = 0
        while stable < 2:
            await self.refresh()
            state = self.hmi.state
            idle = (state[PLAN][self.hmi.group].get("plan_mode") == 0 and state[SYSTEM].get("profile") == 1)
            stable = stable + 1 if idle else 0


async def _interruptible(coro, cancelled):
    """Interrupt read-only setup, never cancel a lease transfer or stop RPC."""
    task = asyncio.create_task(coro)
    try:
        while cancelled is not None and not task.done():
            if cancelled.is_set():
                return None
            await asyncio.wait((task,), timeout=PERIOD)
        return await task
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


@asynccontextmanager
async def servo_session(url, side, limits, status, *, cancelled=None):
    status(lease_owned=False, stop_confirmed=None, mode_exit_confirmed=None, release_confirmed=None)
    async with AsyncExitStack() as stack:
        hmi = await _interruptible(stack.enter_async_context(connection(url, side)), cancelled)
        if hmi is None or (cancelled is not None and cancelled.is_set()):
            yield None
            return
        session = ServoSession(hmi, limits, status)
        await session.acquire()
        stack.push_async_callback(session.release)
        try:
            yield await _interruptible(session.prepare(url, stack), cancelled)
        finally:
            # Relinquish the WebSocket before verifying halt. The stack then
            # closes the worker, releases the lease and closes the HMI, in order.
            if session.reader is not None:
                session.reader.cancel()
                await asyncio.gather(session.reader, return_exceptions=True)
            hmi.tracking = None
            if session.armed:
                await session.stop()
