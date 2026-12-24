"""Discrete Helios-2.1 head position control through the iNex HMI."""

import asyncio
from concurrent.futures import TimeoutError as ResponseTimeout
from functools import partial
import math
import os
import threading
import time

import aiohttp

from common.logsafe import scrub
from common.vendor_runtime import action_schema, tool
from .arm_teach import AcceptedTeachAction, core_tls_context, notify_core
from .feedback import GROUPS, parse_state, validate_url
from .joint_controller import ESTOP, JOINT, LEASE_HEARTBEAT_S, LEASE_RELEASE_TIMEOUT_S, PLAN, SYSTEM, TOPICS
from .joint_move import LeaseReleaseUnconfirmed, RESPONSE_WAIT_S, STATIONARY_SPEED_DEG_S, finite


# iNex SDK 1.0.3 robot_config.h and robot_manager_msgs.h define motion
# partition 3 and a separate power bit 3 (mask 8), as verified in PR #649.
HEAD_PART = 3
HEAD_POWER_MASK = 1 << 3
ANGLES = ("yaw", "pitch")
MOVE_ACTIONS = ("move_pos", "look_at")
MODEL_LIMITS = ((-90, 90), (-30, 40))
PRESETS = {"forward": (0, 0), "left": (45, 0), "right": (-45, 0),
           "up": (0, -20), "down": (0, 20)}
# Use the 50% scale exercised in the head PTP test, nominally 12.5°/s
# against the factory 25°/s at full scale reported in PR #649.
SPEED_SCALE = 0.5
ANGLE_TOLERANCE = 0.5  # Same position tolerance as iNex waypoint teaching.
FEEDBACK_TIMEOUT = 1.5  # Same four-topic feedback budget as InexSession.sample.
RPC_TIMEOUT = 1.5  # Whole request, including transmission.
SEND_TIMEOUT = 0.5
CONNECT_TIMEOUT = 3.0
CLOSE_TIMEOUT = 1.0
MOTION_POLL_TIMEOUT = 0.1
# 180° yaw travel is nominally 14.4 s at this scale. Allow time to settle.
MOVE_TIMEOUT = 20.0
STOP_CONFIRM_TIMEOUT = 3.0  # Allow braking and a fresh feedback cycle after the halt reply.
SHUTDOWN_TIMEOUT = 28.0  # Within the service's 30 s stop grace period.
COMPLETION_TIMEOUT = 90  # Covers admission, motion, the 12 s release, and ACP retries.


class InexRejected(RuntimeError):
    """A controller response that explicitly rejected an RPC."""


class HeadCancelled(RuntimeError):
    """An accepted action received an operator or lifecycle cancellation."""


def error_text(error):
    return scrub(str(error) or type(error).__name__)


def target_angles(action, args):
    if action == "look_at":
        direction = args.get("target", "forward")
        if not isinstance(direction, str) or direction not in PRESETS:
            raise ValueError("target 必须为 forward、left、right、up 或 down")
        return PRESETS[direction]
    target = tuple(args.get(axis, 0) for axis in ANGLES)
    for axis, value, (low, high) in zip(ANGLES, target, MODEL_LIMITS):
        if not finite(value) or not low <= value <= high:
            raise ValueError(f"{axis} 必须为 {low}° 至 {high}° 的有限数值")
    return target


class HeadPositionSession:
    """One WebSocket lease for one head PTP command."""

    def __init__(self, socket):
        self.socket = socket
        self.serial = 0
        self.feedback = {}
        self.owned = False
        self.submitted = False

    async def receive(self, timeout):
        frame = await self.socket.receive_json(timeout=timeout)
        if not isinstance(frame, dict):
            raise RuntimeError("无效的 iNex WebSocket 数据")
        method, data = frame.get("method"), frame.get("params")
        if method == "session/control" and isinstance(data, dict) and data.get("mine") is False:
            self.owned = False
        if method in TOPICS:
            if not isinstance(data, dict):
                raise RuntimeError(f"无效的 iNex {method} 反馈")
            self.feedback[method] = (time.monotonic(), data)
        return frame

    async def rpc(self, method, params, *, timeout=RPC_TIMEOUT):
        self.serial += 1
        request_id = self.serial
        deadline = time.monotonic() + timeout
        await asyncio.wait_for(self.socket.send_json({
            "jsonrpc": "2.0", "id": request_id, "method": method, "params": params,
        }), SEND_TIMEOUT)
        while (remaining := deadline - time.monotonic()) > 0:
            frame = await self.receive(remaining)
            if type(frame.get("id")) is not int or frame["id"] != request_id:
                continue
            reply = frame.get("result")
            if frame.get("error") is not None:
                raise InexRejected(f"iNex 拒绝 {method}")
            if not isinstance(reply, dict):
                raise RuntimeError(f"iNex 返回了无效的 {method} 应答")
            codes = [reply[key] for key in ("status", "reject_reason", "error_code") if key in reply]
            if any(type(code) is int and code != 0 for code in codes):
                raise InexRejected(f"iNex 拒绝 {method}")
            if any(type(code) is not int for code in codes):
                raise RuntimeError(f"iNex 返回了无效的 {method} 应答")
            return reply
        raise TimeoutError(f"等待 iNex {method} 应答超时")

    async def wait_feedback(self, since):
        deadline = time.monotonic() + FEEDBACK_TIMEOUT
        while any(self.feedback.get(topic, (0,))[0] < since for topic in TOPICS):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("等待 iNex 新鲜反馈超时")
            await self.receive(remaining)

    async def acquire(self):
        started = time.monotonic()
        await asyncio.wait_for(self.socket.send_json({
            "jsonrpc": "2.0", "method": "subscribe", "params": list(TOPICS),
        }), SEND_TIMEOUT)
        await self.wait_feedback(started)
        await self.acquire_lease()

    async def acquire_lease(self):
        # The head PTP HMI session uses the lease field and hold heartbeat from PR #649.
        reply = await self.rpc("session/acquire", {
            "name": "Motus Helios Head Position", "force": False, "lease": "",
        })
        if reply.get("mine") is not True:
            raise RuntimeError("iNex 控制权已被占用")
        self.owned = True

    async def heartbeat(self, hold):
        if not self.owned:
            raise RuntimeError("iNex 头部控制权已丢失")
        reply = await self.rpc("session/heartbeat", {"hold": hold})
        if reply.get("mine") is False:
            self.owned = False
        if self.owned:
            try:
                status = await self.rpc("session/status", {})
            except Exception:
                self.owned = False
                raise
            # A takeover notification can arrive while waiting for the status reply.
            self.owned = self.owned and status.get("mine") is True
        if not self.owned or reply.get("ok") is False:
            raise RuntimeError("iNex 未确认头部控制心跳")

    async def limits(self):
        reply = await self.rpc("robot/get_soft_limits", {"part": HEAD_PART})
        low, high = reply.get("q_min_deg"), reply.get("q_max_deg")
        if (type(reply.get("n")) is not int or reply["n"] != len(ANGLES)
                or type(reply.get("status")) is not int
                or not all(isinstance(values, list) and len(values) == len(ANGLES)
                           and all(map(finite, values)) for values in (low, high))):
            raise RuntimeError("iNex 未返回有效的头部软限位")
        bounds = tuple((max(lo, axis_lo), min(hi, axis_hi))
                       for lo, hi, (axis_lo, axis_hi) in zip(low, high, MODEL_LIMITS))
        if any(lo >= hi for lo, hi in bounds):
            raise RuntimeError("iNex 软限位与原厂模型没有有效交集")
        return bounds

    def is_moving(self):
        if not self.owned:
            raise RuntimeError("iNex 头部控制权已丢失")
        now = time.monotonic()
        if any(topic not in self.feedback or now - self.feedback[topic][0] > FEEDBACK_TIMEOUT
               for topic in TOPICS):
            raise TimeoutError("iNex 头部反馈缺失或过期")
        system, plan, estop = (self.feedback[topic][1] for topic in (SYSTEM, PLAN, ESTOP))
        emergency = estop.get("estop_active")
        if emergency is not False and not (type(emergency) is int and emergency == 0):
            raise RuntimeError("iNex 急停已触发或状态未知")
        power, profile, state = (system.get(key) for key in ("powered_mask", "profile", "state"))
        if (type(power) is not int or power < 0 or not power & HEAD_POWER_MASK
                or type(profile) is not int or profile != 1
                or type(state) is not int or state not in (1, 2)):
            raise RuntimeError("请在 iNex HMI 确认头部已上电、控制器就绪且处于关节位置模式")
        groups = ["body", "left_arm", "right_arm"]
        if "head" in plan:  # The HMI can omit the head planner while idle.
            groups.append("head")
        planner = [plan[group].get("planner_state") if isinstance(plan.get(group), dict) else None
                   for group in groups]
        active = plan.get("global_active")
        if (type(active) is not int or active not in (0, 1)
                or any(type(value) is not int or value not in (0, 1, 2, 3) for value in planner)):
            raise RuntimeError("iNex 规划器故障或状态未知")
        return bool(state == 2 or active or any(value in (1, 2) for value in planner))

    def positions(self):
        joints = parse_state({"method": JOINT, "params": self.feedback[JOINT][1]})
        angles = {joint["name"]: math.degrees(joint["q"]) for joint in joints}
        positions = {("body" if group == "waist" else group): [angles[name] for name in names]
                     for group, names in GROUPS.items()}
        speeds = [joint.get("dq") for joint in joints if joint["name"] in GROUPS["head"]]
        if (not all(finite(angle) for values in positions.values() for angle in values)
                or not all(map(finite, speeds))):
            raise RuntimeError("iNex 头部位置或速度反馈无效")
        return positions, max(abs(math.degrees(speed)) for speed in speeds)

    @staticmethod
    def check_cancel(cancel):
        if cancel.is_set():
            raise HeadCancelled("头部动作已取消")

    async def move(self, target, cancel):
        bounds = await self.limits()
        await self.wait_feedback(time.monotonic())
        self.check_cancel(cancel)
        await self.heartbeat(True)
        self.check_cancel(cancel)
        if self.is_moving():
            raise RuntimeError("iNex 规划器正在运行")
        positions, speed = self.positions()
        if speed > STATIONARY_SPEED_DEG_S:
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
                **positions, "part": HEAD_PART, "speed_scale": SPEED_SCALE,
            })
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
                await self.heartbeat(True)
                next_heartbeat = time.monotonic() + LEASE_HEARTBEAT_S
            moving = self.is_moving()
            if not moving and all(self.feedback[topic][0] > submitted_at for topic in TOPICS):
                latest, speed = self.positions()
                actual = latest["head"]
                if speed <= STATIONARY_SPEED_DEG_S and all(
                    abs(a - b) <= ANGLE_TOLERANCE for a, b in zip(actual, target)
                ):
                    self.submitted = False
                    return actual
            try:
                await self.receive(MOTION_POLL_TIMEOUT)
            except asyncio.TimeoutError:
                pass
        raise TimeoutError("头部未在规定时间内到位停稳")

    async def regain_unowned_lease(self):
        status = await self.rpc("session/status", {})
        if status.get("mine") is True:
            self.owned = True
            return
        if status.get("held") is not False or status.get("mine") is not False:
            raise RuntimeError("iNex 控制权仍被占用或状态未知")
        await self.acquire_lease()

    async def halt(self):
        if not self.owned:
            raise RuntimeError("iNex 未持有头部控制权")
        # The SDK HaltReq and the head control path in PR #649 scope this to HEAD.
        # The HMI may omit numeric codes. Verify standstill separately from the RPC reply.
        await self.rpc("robot/halt", {"part": HEAD_PART, "brake_level": 0})

    async def confirm_standstill(self):
        deadline = time.monotonic() + STOP_CONFIRM_TIMEOUT
        while (remaining := deadline - time.monotonic()) > 0:
            await asyncio.wait_for(self.wait_feedback(time.monotonic()), remaining)
            if not self.is_moving() and self.positions()[1] <= STATIONARY_SPEED_DEG_S:
                return
        raise TimeoutError("iNex 未确认头部已停稳")

    async def release_lease(self):
        try:
            await self.rpc("session/release", {}, timeout=LEASE_RELEASE_TIMEOUT_S)
            status = await self.rpc("session/status", {})
        except (TimeoutError, asyncio.TimeoutError) as exc:
            raise LeaseReleaseUnconfirmed(
                f"iNex session/release 租约释放未确认（已等待最多 {LEASE_RELEASE_TIMEOUT_S:g} 秒）"
            ) from exc
        if status.get("mine") is not False:
            raise RuntimeError("iNex 未确认释放头部控制权")
        self.owned = False

    async def release(self):
        failures = []
        warning = None

        async def attempt(operation, description):
            try:
                await operation()
            except Exception as exc:
                failures.append(f"{description}（{error_text(exc)}）")

        if self.submitted and not self.owned:
            # Only recover an unowned lease. A new owner retains authority over the robot.
            await attempt(self.regain_unowned_lease, "失去租约后无法制动，头部停稳未确认")
        if self.owned:
            if self.submitted:
                await attempt(self.halt, "头部制动请求失败")
            if self.owned:
                await attempt(partial(self.heartbeat, False), "停止保持心跳失败")
            if self.submitted:
                await attempt(self.confirm_standstill, "头部停稳未确认")
            if self.owned:
                try:
                    await self.release_lease()
                except LeaseReleaseUnconfirmed as exc:
                    warning = error_text(exc)
                except Exception as exc:
                    failures.append(f"头部租约释放未确认（{error_text(exc)}）")
        if failures:
            if warning:
                failures.append(warning)
            raise RuntimeError("；".join(failures))
        return warning


class HeliosHeadPosition:
    PREFIX = "head"

    def __init__(self, state_url, *, motion_gate, motion_enabled=True, completion=None):
        self.url = validate_url(state_url)
        self.motion_gate = motion_gate
        self.motion_enabled = motion_enabled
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
            "confirm_motion": {"type": "boolean", "const": True,
                               "description": "确认执行本次头部运动"},
        })
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": list(MOVE_ACTIONS)}}},
            "then": {"required": ["confirm_motion"]},
        }]
        for action in MOVE_ACTIONS:
            schema["x-action-params"][action]["required"] = ["confirm_motion"]
        schema["x-action-params"]["status"]["readOnly"] = True
        schema["x-completion"] = {"actions": list(MOVE_ACTIONS), "timeout": COMPLETION_TIMEOUT}
        # Head, arm and body motions contend for the same robot-wide iNex lease.
        schema["x-resource"] = [self.PREFIX, "arm", "waist", "leg"]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {event: {"action": "cancel"}
                             for event in ("on_interrupt_motion", "on_interrupt_all")}
        return tool(self.PREFIX, "actuator", "Helios-2.1 两轴头部位置控制", schema)

    def start(self):
        with self.condition:
            self.enabled = self.motion_enabled

    def stop(self, *, wait_for_motion=True):
        with self.condition:
            self.enabled = False
            active = self.cancel
            if active is not None:
                active.set()
                # Driver shutdown must allow the request thread to stop and release its lease.
                if wait_for_motion:
                    self.condition.wait_for(lambda: self.cancel is not active, SHUTDOWN_TIMEOUT)
            return {"state": "idle"}

    def _cancel_motion(self):
        if self.cancel is None:
            return {"state": "ready" if self.enabled else "idle"}
        self.cancel.set()
        return {"state": "cancelling"}

    def dispatch(self, action, args):
        if action == "start":
            self.start()
            return self.dispatch("info", {})
        if action == "stop":
            return self.stop(wait_for_motion=False)
        if action in ("info", "status", "cancel"):
            with self.condition:
                if action == "cancel":
                    return self._cancel_motion()
                if not self.motion_enabled:
                    return {"state": "unavailable", "reason": "HELIOS_JOINT_MOVE_ENABLED=0"}
                state = "moving" if self.cancel is not None else "ready" if self.enabled else "idle"
                result = {"state": state}
                if action == "status" and self.last_result is not None:
                    result["last_result"] = dict(self.last_result)
                return result
        if action not in MOVE_ACTIONS:
            return {"error": f"未知头部动作 {action}"}
        if not self.motion_enabled:
            return {"state": "unavailable", "error": "HELIOS_JOINT_MOVE_ENABLED=0"}
        if args.get("confirm_motion") is not True:
            return {"error": "请传入 confirm_motion=true 确认本次头部运动"}
        try:
            target = target_angles(action, args)
            completion = self.completion
            if completion is None:
                endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
                context = core_tls_context(endpoint)
                completion = partial(notify_core, endpoint=endpoint, context=context, tool_name=self.PREFIX)
        except (OSError, ValueError) as exc:
            return {"error": error_text(exc)}
        with self.condition:
            if not self.enabled:
                return {"error": "head 卡片已停用"}
            if not self.motion_gate.acquire(blocking=False):
                return {"error": "Helios Driver 正在执行其他运动"}
            admission = AcceptedTeachAction(self.PREFIX)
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
        except HeadCancelled:
            result.update(state="cancelled")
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
        async with aiohttp.ClientSession() as client:
            socket = await asyncio.wait_for(
                client.ws_connect(self.url, max_msg_size=256 * 1024), CONNECT_TIMEOUT
            )
            try:
                session = HeadPositionSession(socket)
                motion_error = None
                try:
                    await session.acquire()
                    session.check_cancel(cancel)
                    actual = await session.move(target, cancel)
                except Exception as exc:
                    motion_error = exc
                    raise
                finally:
                    try:
                        warning = await session.release()
                        if warning and motion_error is not None:
                            raise RuntimeError(warning)
                    except Exception as exc:
                        if motion_error is None:
                            raise
                        raise RuntimeError(f"{error_text(motion_error)}；清理失败（{error_text(exc)}）") from motion_error
                    if motion_error is not None and session.submitted and not isinstance(motion_error, HeadCancelled):
                        raise RuntimeError(f"{error_text(motion_error)}；已确认头部停稳并释放租约") from motion_error
                details = {"actual_deg": dict(zip(ANGLES, actual))}
                if warning:
                    details["release_warning"] = warning
                    print(f"[{self.PREFIX}] {warning}", flush=True)
                return details
            finally:
                try:
                    await asyncio.wait_for(socket.close(), CLOSE_TIMEOUT)
                except (TimeoutError, asyncio.TimeoutError):
                    pass
