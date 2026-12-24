"""Discrete Helios-2.1 head position control through the iNex HMI."""

import asyncio
from concurrent.futures import TimeoutError as ResponseTimeout
from functools import partial
import os
import threading
import time

from common.logsafe import scrub
from common.vendor_runtime import action_schema, tool
from .arm_teach import AcceptedTeachAction, core_tls_context, notify_core
from .feedback import GROUPS
from .joint_controller import (FEEDBACK_TIMEOUT_S, IDLE_PLANNER_STATES, JOINT, LEASE_HEARTBEAT_S,
                               MOVING_PLANNER_STATES, PLAN, SYSTEM, TOPICS, InexRejected, InexSession,
                               global_activity, joint_values_deg, motion_state, planner_state, stationary)
from .joint_move import LeaseReleaseUnconfirmed, RESPONSE_WAIT_S, finite


ANGLES = ("yaw", "pitch")
MOVE_ACTIONS = ("move_pos", "look_at")
MODEL_LIMITS = ((-90, 90), (-30, 40))
PRESETS = {"forward": (0, 0), "left": (45, 0), "right": (-45, 0),
           "up": (0, -20), "down": (0, 20)}
# Use the 50% scale exercised in the head PTP test, nominally 12.5°/s
# against the factory 25°/s at full scale reported in PR #649.
SPEED_SCALE = 0.5
ANGLE_TOLERANCE = 0.5  # Same position tolerance as iNex waypoint teaching.
MOTION_POLL_TIMEOUT = 0.1
# 180° yaw travel is nominally 14.4 s at this scale. Allow time to settle.
MOVE_TIMEOUT = 20.0
STOP_CONFIRM_TIMEOUT = 3.0  # Allow braking and a fresh feedback cycle after the halt reply.
SHUTDOWN_TIMEOUT = 27.5  # Covers an in-flight lease check and cleanup within the 30 s service grace.
COMPLETION_TIMEOUT = 90  # Covers admission, motion, the 12 s release, and ACP retries.


class HeadCancelled(RuntimeError):
    """An accepted action received an operator or lifecycle cancellation."""

    release_warning: str | None = None


def error_text(error):
    return scrub(str(error) or type(error).__name__)


def target_angles(action, args):
    if action == "look_at":
        direction = args.get("target")
        if direction is None:
            direction = "forward"
        if not isinstance(direction, str) or direction not in PRESETS:
            raise ValueError("target 必须为 forward、left、right、up 或 down")
        return PRESETS[direction]
    target = tuple(0 if args.get(axis) is None else args[axis] for axis in ANGLES)
    for axis, value, (low, high) in zip(ANGLES, target, MODEL_LIMITS):
        if not finite(value) or not low <= value <= high:
            raise ValueError(f"{axis} 必须为 {low}° 至 {high}° 的有限数值")
    return target


class HeadPositionSession(InexSession):
    """Head PTP over the shared iNex HMI session."""

    rpc_send_timeout_s = 0.5
    rpc_reply_timeout_s = 1.5

    def __init__(self):
        super().__init__("head")
        self.submitted = False

    async def acquire(self):
        await self.wait_feedback()
        # The head PTP HMI session uses the lease field and hold heartbeat from PR #649.
        await self.acquire_lease("Motus Helios Head Position", lease="")

    async def limits(self):
        bounds = tuple((max(low, model_low), min(high, model_high))
                       for (low, high), (model_low, model_high) in zip(await self.soft_limits(), MODEL_LIMITS))
        if any(low >= high for low, high in bounds):
            raise RuntimeError("iNex 软限位与原厂模型没有有效交集")
        return bounds

    def planner_feedback(self, groups):
        plan = self.messages[PLAN][1]
        # PTP feedback can omit idle partitions, unlike selected-part waypoint feedback.
        try:
            active = global_activity(plan)
            states = tuple(planner_state(plan, group) for group in groups if group in plan)
        except RuntimeError as exc:
            raise RuntimeError("iNex 规划器故障或状态未知") from exc
        if active not in (0, 1) or any(
            state not in IDLE_PLANNER_STATES + MOVING_PLANNER_STATES for state in states
        ):
            raise RuntimeError("iNex 规划器故障或状态未知")
        return active, states

    def is_moving(self):
        self.require_lease()
        now = time.monotonic()
        if any(topic not in self.messages or now - self.messages[topic][0] > FEEDBACK_TIMEOUT_S
               for topic in TOPICS):
            raise TimeoutError("iNex 头部反馈缺失或过期")
        system, powered, emergency = self.controller_status()
        if emergency:
            raise RuntimeError("iNex 急停已触发或状态未知")
        active, states = self.planner_feedback(("body", "left_arm", "right_arm", "head"))
        state = motion_state(system, powered, emergency, states, active)
        # The HMI PTP command requires joint position profile (1).
        profile = self.messages[SYSTEM][1].get("profile")
        if state == "fault" or type(profile) is not int or profile != 1:
            raise RuntimeError("请在 iNex HMI 确认头部已上电、控制器就绪且处于关节位置模式")
        return state == "running"

    def positions(self):
        joints = self.messages[JOINT][1]
        angles, speeds = self.joint_feedback(joints)
        positions = {self.group: list(angles)}
        # PTP carries the other partitions' current positions along with the head target.
        for group in GROUPS:
            if group == self.group:
                continue
            positions["body" if group == "waist" else group] = list(joint_values_deg(joints, "pos", group))
        return positions, speeds

    @staticmethod
    def check_cancel(cancel):
        if cancel.is_set():
            raise HeadCancelled("头部动作已取消")

    async def move(self, target, cancel):
        bounds = await self.limits()
        await self.wait_feedback()
        self.check_cancel(cancel)
        await self.renew_lease(hold=True)
        self.check_cancel(cancel)
        if self.is_moving():
            raise RuntimeError("iNex 规划器正在运行")
        positions, speeds = self.positions()
        if not stationary(speeds):
            raise RuntimeError("请等待头部停稳")
        actual = positions["head"]
        if any(not low - ANGLE_TOLERANCE <= angle <= high + ANGLE_TOLERANCE
               for angle, (low, high) in zip(actual, bounds)):
            raise RuntimeError("当前头部姿态超出允许的起始范围")
        if any(not low <= angle <= high for angle, (low, high) in zip(target, bounds)):
            raise ValueError("目标角度超出 iNex 头部软限位")
        if all(abs(a - b) <= ANGLE_TOLERANCE for a, b in zip(actual, target)):
            return actual
        positions["head"] = list(target)
        # A lost start reply is ambiguous, so cleanup is required from this point.
        self.submitted = True
        try:
            reply = await self.rpc("robot/start_movetojoint", {
                **positions, "part": self.part, "speed_scale": SPEED_SCALE,
            }, feedback_ack=True)
        except InexRejected:
            self.submitted = False
            raise
        active = reply.get("motion_active")
        if type(active) is int and active == 0:
            self.submitted = False
        if type(active) is not int or active != 1:
            raise RuntimeError("iNex 未确认头部动作已启动")
        submitted_at = time.monotonic()
        deadline = submitted_at + MOVE_TIMEOUT
        next_heartbeat = submitted_at
        while (now := time.monotonic()) < deadline:
            self.check_cancel(cancel)
            if now >= next_heartbeat:
                await self.renew_lease(hold=True)
                self.check_cancel(cancel)
                next_heartbeat = time.monotonic() + LEASE_HEARTBEAT_S
            moving = self.is_moving()
            if not moving and all(self.messages[topic][0] > submitted_at for topic in TOPICS):
                latest, speeds = self.positions()
                actual = latest["head"]
                if stationary(speeds) and all(
                    abs(a - b) <= ANGLE_TOLERANCE for a, b in zip(actual, target)
                ):
                    self.submitted = False
                    return actual
            try:
                await self.receive(time.monotonic() + MOTION_POLL_TIMEOUT)
            except (TimeoutError, asyncio.TimeoutError):
                pass
        raise TimeoutError("头部未在规定时间内到位停稳")

    async def confirm_standstill(self):
        deadline = time.monotonic() + STOP_CONFIRM_TIMEOUT
        while time.monotonic() < deadline:
            await self.wait_feedback(topics=(PLAN, JOINT), deadline=deadline)
            active, states = self.planner_feedback((self.plan_group,))
            # Without a head planner, require global idle before confirming standstill.
            idle = states[0] in IDLE_PLANNER_STATES if states else active == 0
            if idle:
                _, speeds = self.joint_feedback(self.messages[JOINT][1])
                if stationary(speeds):
                    return
        raise TimeoutError("iNex 未确认头部已停稳")

    async def drop_hold(self):
        accepted = await self.send_heartbeat(hold=False)
        if self.owned and not accepted:
            raise RuntimeError("iNex 未确认停止保持心跳")

    async def release(self):
        failures = []
        warning = None

        async def attempt(operation, description):
            try:
                await operation()
            except Exception as exc:
                failures.append(f"{description}（{error_text(exc)}）")

        # Like arm and waist stop, halt the submitted part even after lease loss.
        self.stopping = True
        if self.submitted:
            await attempt(partial(self.halt, lease=False), "头部制动请求失败")
        if self.owned:
            await attempt(self.drop_hold, "停止保持心跳失败")
        if self.submitted:
            await attempt(self.confirm_standstill, "头部停稳未确认")
        try:
            await self.release_lease()
        except LeaseReleaseUnconfirmed as exc:
            warning = f"头部租约释放未确认（{error_text(exc)}）"
        except Exception as exc:
            failures.append(f"头部租约释放未确认（{error_text(exc)}）")
        await attempt(self.close, "关闭 iNex 会话失败")
        if failures:
            if warning:
                failures.append(warning)
            raise RuntimeError("；".join(failures))
        return warning


class HeliosHeadPosition:
    PREFIX = "head"

    def __init__(self, controller, *, motion_gate, completion=None):
        self.control = controller
        self.motion_gate = motion_gate
        self.completion = completion
        self.condition = threading.Condition()
        self.enabled = False
        self.cancel = None
        self.last_result = None

    def get_tool(self):
        schema = action_schema({
            "move_pos": (["yaw", "pitch", "confirm_motion"], "转到指定头部关节角度（度）"),
            "look_at": (["target", "confirm_motion"], "看向预设方向"),
            "cancel": ([], "取消本卡正在执行的头部动作"),
            "status": ([], "查看本卡状态和最近一次动作的终态"),
        }, {
            **{axis: {"type": "number", "minimum": low, "maximum": high, "default": 0,
                      "description": f"{label}，模型限位 {low}° 至 {high}°"}
               for axis, (low, high), label in zip(ANGLES, MODEL_LIMITS, ("偏航角", "俯仰角"))},
            "target": {"type": "string", "enum": list(PRESETS), "default": "forward",
                       "description": "头部预设方向"},
            "confirm_motion": {"type": "boolean", "description": "确认执行本次头部运动"},
        })
        for action in MOVE_ACTIONS:
            schema["x-action-params"][action]["required"] = ["confirm_motion"]
        schema["x-action-params"]["status"]["readOnly"] = True
        schema["x-completion"] = {"actions": list(MOVE_ACTIONS), "timeout": COMPLETION_TIMEOUT}
        # Head, arm and body motions contend for the same robot-wide iNex lease.
        schema["x-resource"] = [self.PREFIX, "arm", "waist", "leg"]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {event: {"action": "cancel"}
                             for event in ("on_interrupt_motion", "on_interrupt_all")}
        description = "Helios-2.1 两轴头部位置控制"
        if self.control is None:
            description += "（当前运动已禁用）"
        return tool(self.PREFIX, "actuator", description, schema)

    def start(self):
        with self.condition:
            self.enabled = self.control is not None

    def stop(self):
        with self.condition:
            self.enabled = False
            if self.cancel is not None:
                self.cancel.set()
            return {"state": "idle"}

    def wait_for_shutdown(self, deadline):
        with self.condition:
            return self.condition.wait_for(lambda: self.cancel is None, max(0, deadline - time.monotonic()))

    def _cancel_motion(self):
        if self.cancel is None:
            return {"state": "ready" if self.enabled else "idle"}
        self.cancel.set()
        return {"state": "cancelling"}

    def dispatch(self, action, args):
        if action in ("info", self.PREFIX):
            return self.get_tool()
        if action == "start":
            self.start()
        if action == "stop":
            return self.stop()
        if action in ("start", "status", "cancel"):
            with self.condition:
                if action == "cancel":
                    return self._cancel_motion()
                if self.control is None:
                    return {"state": "unavailable", "reason": "HELIOS_JOINT_MOVE_ENABLED=0"}
                state = "moving" if self.cancel is not None else "ready" if self.enabled else "idle"
                result = {"state": state}
                if action == "status" and self.last_result is not None:
                    result["last_result"] = dict(self.last_result)
                return result
        if action not in MOVE_ACTIONS:
            return None
        if self.control is None:
            return {"state": "unavailable", "error": "HELIOS_JOINT_MOVE_ENABLED=0"}
        if args.get("confirm_motion") is not True:
            raise ValueError("请传入 confirm_motion=true 确认本次头部运动")
        target = target_angles(action, args)
        try:
            completion = self.completion
            if completion is None:
                endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
                context = core_tls_context(endpoint)
                completion = partial(notify_core, endpoint=endpoint, context=context, tool_name=self.PREFIX)
        except (OSError, ValueError) as exc:
            return {"error": error_text(exc)}
        with self.condition:
            if not self.enabled:
                return {"error": "head 卡片已停用"}
            if not self.motion_gate.acquire(blocking=False):
                return {"error": "Helios Driver 正在执行其他运动"}
            admission = AcceptedTeachAction(self.PREFIX, prefix="helios-head")
            self.cancel = cancel = threading.Event()
            try:
                threading.Thread(target=self.run_action, args=(admission, target, cancel, completion),
                                 name=self.PREFIX, daemon=True).start()
            except RuntimeError as exc:
                self.cancel = None
                self.motion_gate.release()
                return {"error": error_text(exc)}
        return {"state": "running", "action_id": admission, "target_deg": dict(zip(ANGLES, target))}

    def response_sent(self, action_id):
        if isinstance(action_id, AcceptedTeachAction) and action_id.tool_name == self.PREFIX:
            if not action_id.written.done():
                action_id.written.set_result(None)

    def run_action(self, admission, target, cancel, completion):
        result = {"action_id": str(admission), "target_deg": dict(zip(ANGLES, target))}
        try:
            # Delay motion and terminal delivery until the MCP admission reply is written.
            try:
                admission.written.result(timeout=RESPONSE_WAIT_S)
            except ResponseTimeout as exc:
                raise RuntimeError("MCP 动作受理回执未在规定时间内发出") from exc
            details = asyncio.run(self._execute(target, cancel))
            result.update(state="completed", **details)
        except HeadCancelled as exc:
            result.update(state="cancelled")
            if exc.release_warning:
                result["release_warning"] = exc.release_warning
        except Exception as exc:
            result.update(state="error", error=error_text(exc))
        finally:
            with self.condition:
                self.last_result = result
                self.cancel = None
                self.motion_gate.release()
                self.condition.notify_all()
        try:
            asyncio.run(completion(result))
        except Exception as exc:
            print(f"[{self.PREFIX}] ACP {admission}: {error_text(exc)}", flush=True)

    async def _execute(self, target, cancel):
        HeadPositionSession.check_cancel(cancel)
        with self.control.reserve_head() as url:
            return await self._move_head(url, target, cancel)

    async def _move_head(self, url, target, cancel):
        session = HeadPositionSession()
        motion_error = None
        try:
            await session.open(url, acquire=False)
            await session.acquire()
            session.check_cancel(cancel)
            actual = await session.move(target, cancel)
        except Exception as exc:
            motion_error = exc
            raise
        finally:
            try:
                warning = await session.release()
            except Exception as exc:
                if motion_error is None:
                    raise
                raise RuntimeError(f"{error_text(motion_error)}；清理失败（{error_text(exc)}）") from motion_error
            if warning:
                print(f"[{self.PREFIX}] {warning}", flush=True)
            if isinstance(motion_error, HeadCancelled):
                motion_error.release_warning = warning
            elif motion_error is not None and (session.submitted or warning):
                message = error_text(motion_error)
                if session.submitted:
                    message += "；已确认头部停稳"
                if warning:
                    message += f"；{warning}"
                raise RuntimeError(message) from motion_error
        details = {"actual_deg": dict(zip(ANGLES, actual))}
        if warning:
            details["release_warning"] = warning
        return details
