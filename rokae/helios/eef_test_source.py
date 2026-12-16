"""Canvas-only integration fixture for the local Helios ServoL card."""

import asyncio
from copy import deepcopy
import json
import math
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from functools import partial

from common.control import rotation
from common.vendor_runtime import action_schema, tool
from .arm_teach import AcceptedTeachAction, core_tls_context, notify_core
from .servo_eef import DRIVER_STOP_TIMEOUT_S


class EefTestSource:
    PREFIX = "eef_test_source"
    MODES = ("preview", "missing_obs", "stale_obs", "hold", "micro_z")
    LIFT_M = 0.025
    PERIOD_S = 50.0
    START_TIMEOUT_S = 8.0
    HOLD_S = 2.0
    MOTION = {"execute_hold": "hold", "execute_micro_z": "micro_z"}

    def __init__(self, namespace, ros2, servo, *, completion=None):
        self.ros2 = ros2
        self.servo = servo
        self.topic = f"/{namespace}/eef_test_source/target"
        self.outputs = [{"topic": self.topic, "format": "control/eef"}]
        self.lock = threading.Lock()
        self.node = None
        self.mode = "preview"
        self.seq = 0
        self.session = None
        self.preview = None
        self.completion = completion
        self.receipts = ThreadPoolExecutor(max_workers=1, thread_name_prefix="eef-test-acp")
        self.admission = None
        self.last_action = None
        self.closing = False
        self.result = {"state": "idle", "sent": 0}

    def get_tool(self):
        lift_mm = self.LIFT_M * 1000
        mode = {"type": "string", "enum": list(self.MODES), "default": "preview", "title": "测试模式"}
        schema = action_schema({
            "start": ([], "Prepare the source without sending commands"),
            "stop": ([], "Stop publishing immediately"),
            "stop_sending": ([], "停止发送：取消测试和预览，仅停止源卡发包，不确认机械臂停稳"),
            "info": ([], "Inspect the last packet and receiver status"),
            "read_timing": ([], "查看验收数据：只读最近一次实动的编号、终态和时序，不发送指令"),
            "run_test": ([], "预览或发送时间戳拒绝测试；不执行保持和微动"),
            "execute_hold": (["confirm"], "进入 ServoL 并保持实测位姿 2 秒"),
            "execute_micro_z": (["confirm"], f"执行一次 world +Z {lift_mm:g} mm 往返"),
        }, {"mode": mode, "confirm": {"type": "boolean", "default": False,
                                    "description": "确认本次实机动作，已核对选臂、净空和急停"}})
        for action in self.MOTION:
            schema["x-action-params"][action]["required"] = ["confirm"]
        # Include setup, the full round trip, and stop confirmation.
        schema["x-completion"] = {"actions": list(self.MOTION), "timeout": 130}
        for action in ("start", "stop", "info"):
            schema["x-action-params"].pop(action)
        schema.update({"x-is-dangerous": True,
                       "x-hooks": {key: {"action": "stop"} for key in
                                   ("on_interrupt_motion", "on_interrupt_all")}})
        definition = tool(self.PREFIX, "actuator", f"末端联调：预览、时间戳拒绝、保持或单次 {lift_mm:g} mm 微动。",
                          schema, topic_out=self.outputs)
        definition["configSchema"] = {"type": "object", "properties": {"mode": mode}}
        return definition

    def start(self):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        node = Node("helios_eef_test_source", context=self.ros2.ctx_core)
        try:
            pub = node.create_publisher(String, self.topic, qos_profile_sensor_data)
            self.publish = lambda data: pub.publish(String(data=data))
            node.create_timer(0.05, self._tick)
            self.ros2.executor_core.add_node(node)
        except BaseException:
            node.destroy_node()
            raise
        self.node = node

    def stop(self):
        with self.lock:
            self.closing = True
            self._finish("idle", "Driver shutdown")
        self.receipts.shutdown(wait=True)
        if self.node is not None:
            self.ros2.executor_core.remove_node(self.node)
            self.node.destroy_node()
            self.node = None

    def _finish(self, state, reason):
        self.preview = None
        session = self.session
        self.session = None
        if self.admission is not None:
            if session is None:
                return  # Already waiting for this session's stop result.
            self.result.update(state="stopping", reason=reason)
            self.receipts.submit(self._complete, self.admission, session, state, dict(self.result), self.callback)
            return
        self.result.update(state=state, reason=reason)

    def response_sent(self, action_id):
        with self.lock:
            if action_id is self.admission and self.admission is not None and not action_id.written.done():
                action_id.written.set_result(None)

    def _complete(self, admission, session, outcome, result, callback):
        # End of publication is not proof of a halt. Wait off the ROS executor.
        def remaining(limit):
            return max(0, min(limit, self.servo.shutdown_deadline - time.monotonic()))

        try:
            session.join(timeout=remaining(DRIVER_STOP_TIMEOUT_S))
            if not self.servo.lifecycle.acquire(timeout=remaining(2)):
                raise TimeoutError("Servo lifecycle busy at completion")
            try:
                status = self.servo.info()
                same_session = self.servo.thread is session
            finally:
                self.servo.lifecycle.release()
            if session.is_alive() or not same_session:
                raise RuntimeError("Servo session changed or stop timed out")
            result["timing"] = dict(status["timing"])
            result["stop_confirmed"] = status.get("stop_confirmed")
            terminal_states = ("paused", "idle") if outcome == "idle" else ("paused",)
            if result["stop_confirmed"] is not True or status["state"] not in terminal_states:
                raise RuntimeError(status.get("reason") or "ServoL stop unconfirmed")
            if outcome == "completed" and status.get("reason") != "TCP command stream expired":
                raise RuntimeError("Servo stopped before expected stream expiry")
            result["state"] = "cancelled" if outcome == "idle" else outcome
        except Exception as exc:
            result.update(state="error", reason=f"{result['reason']}: {exc}")
        try:
            admission.written.result(timeout=remaining(5))
            # Keep the full packet in info; the canvas truncates long ACP results.
            receipt = {key: result[key] for key in ("state", "reason", "stop_confirmed", "action_id",
                                                    "action", "side", "sent", "peak_actual_mm") if key in result}
            async def deliver():
                await asyncio.wait_for(callback(receipt), remaining(12))

            asyncio.run(deliver())
        except Exception as exc:
            result["acp_error"] = str(exc) or type(exc).__name__
            print(f"[{self.PREFIX}] ACP {admission}: {result['acp_error']}", flush=True)
        finally:
            with self.lock:
                self.result = result
                self.last_action = {k: v for k, v in result.items() if k != "last_packet"}
                self.admission = None

    def _packet(self, status, now_ms):
        stamp = status.get("actual_tcp_stamp_ms")
        pose = status.get("actual_tcp")
        if type(stamp) is not int or not 0 <= now_ms - stamp <= 200:
            raise ValueError("Fresh TCP feedback required")
        if (not isinstance(pose, (list, tuple)) or len(pose) != 7
                or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)
                or not rotation.is_unit(pose[3:])):
            raise ValueError("Invalid TCP pose")
        packet = {"schema": "motus.control/1", "source": self.PREFIX, "mode": "eef_pose",
                  "frame": "world", "dof": 7, "seq": self.seq + 1, "stamp_ms": now_ms,
                  "ttl_ms": 150, "values": list(pose)}
        if self.mode != "missing_obs":
            packet["obs_stamp_ms"] = stamp - 1000 if self.mode == "stale_obs" else stamp
        return packet

    def _prepare_micro(self, action, status, pose):
        now = time.monotonic()
        session = self.servo.thread
        if action == "run_test":
            self.preview = (session, status["side"], tuple(pose), now + 15)
            peak = list(pose)
            peak[2] += self.LIFT_M
            self.result = {"state": "preview", "sent": 0, "side": status["side"],
                           "frame": "world", "origin": list(pose), "peak": peak,
                           "return_to_start": True, "valid_seconds": 15}
            return
        preview, self.preview = self.preview, None
        if preview is None:
            raise ValueError("Preview micro_z first")
        previous, side, origin, expires = preview
        if (now >= expires or session is not previous or side != status["side"]
                or math.dist(origin[:3], pose[:3]) > 0.0005
                or rotation.angle_between(origin[3:], pose[3:]) > math.radians(0.5)):
            raise ValueError("Preview expired or arm changed; preview again")
        self.session, self.side, self.origin = session, side, origin
        self.last_target = origin
        self.last_tick = now
        self.motion_start = None
        self.deadline = now + self.START_TIMEOUT_S
        self.result = {"state": "running", "sent": 0, "side": side, "peak_actual_mm": 0.0}

    def _micro_target(self, packet, status, now):
        actual = packet["values"]
        tick_gap = now - self.last_tick
        if tick_gap > 0.12:
            raise ValueError(f"Micro test tick gap {tick_gap * 1000:.1f} ms exceeded 120 ms")
        rejection = status.get("command_rejection")
        if rejection:
            raise ValueError(f"Micro test target rejected by servo_eef: {rejection}")
        position_error = math.dist(actual[:3], self.last_target[:3])
        if position_error > 0.001:
            raise ValueError(f"Micro test TCP position error {position_error * 1000:.3f} mm exceeded 1 mm")
        orientation_error = rotation.angle_between(actual[3:], self.origin[3:])
        if orientation_error > math.radians(1):
            raise ValueError(f"Micro test TCP orientation error {math.degrees(orientation_error):.3f} deg exceeded 1 deg")
        self.last_tick = now
        if status["state"] == "running" and self.motion_start is None:
            self.motion_start = now
            self.deadline = now + self.PERIOD_S + 0.5
        if self.motion_start is not None and status["state"] != "running":
            raise ValueError("Servo no longer running")
        elapsed = 0 if self.motion_start is None else min(now - self.motion_start, self.PERIOD_S)
        target = list(self.origin)
        target[2] += self.LIFT_M * (1 - math.cos(math.tau * elapsed / self.PERIOD_S)) / 2
        self.last_target = packet["values"] = target
        self.result["peak_actual_mm"] = max(self.result["peak_actual_mm"], (actual[2] - self.origin[2]) * 1000)

    def _tick(self):
        with self.lock:
            if self.session is None:
                return
            try:
                now = time.monotonic()
                if now >= self.deadline:
                    if self.mode in self.MOTION.values() and self.motion_start is None:
                        self._finish("error", "Servo did not enter running state")
                    else:
                        self._finish("completed", "End of stream")
                    return
                status = self.servo.info()
                if (self.servo.thread is not self.session or status["side"] != self.side
                        or status["input_topic"] != self.topic or not status["enabled"]
                        or status["state"] not in ("waiting", "preparing", "running")
                        or self.servo.cancelled.is_set()):
                    self._finish("error", "Servo session changed or stopped")
                    return
                if status["state"] == "preparing" and self.motion_start is None:
                    if self.mode == "micro_z":
                        self.last_tick = now
                    return
                if status["state"] != "running" and self.motion_start is not None:
                    self._finish("error", "Servo no longer running")
                    return
                packet = self._packet(status, int(time.time() * 1000))
                if self.mode == "micro_z":
                    self._micro_target(packet, status, now)
                elif self.mode == "hold" and self.motion_start is None and status["state"] == "running":
                    self.motion_start = now
                    self.deadline = now + self.HOLD_S
                self.publish(json.dumps(packet, allow_nan=False))
                self.seq += 1
                self.result.update(last_packet=packet, sent=self.result["sent"] + 1)
            except Exception as exc:
                self._finish("error", str(exc))

    def _receiver_blocker(self, status):
        if not status["enabled"]:
            return "servo_eef is disabled in this deployment"
        topic = status["input_topic"]
        if not topic:
            return "servo_eef has no input topic; connect this source and start the receiver"
        if topic != self.topic:
            return f"servo_eef is connected to {topic}; expected {self.topic}"
        state = status["state"]
        if state != "waiting":
            detail = status.get("reason")
            return f"servo_eef is {state}" + (f": {detail}" if detail else "; expected waiting")
        if self.servo.cancelled.is_set():
            return "servo_eef is stopping; wait for the receiver to stop"
        if self.servo.thread is None:
            return "servo_eef has no active session; start or resume the receiver"
        return None

    def dispatch(self, action, args):
        with self.lock:
            if action == "read_timing":
                return {"pending_action_id": str(self.admission) if self.admission is not None else None,
                        "last_action": deepcopy(self.last_action)}
            if action in ("config", "start"):
                mode = args.get("mode", self.mode)
                if mode not in self.MODES:
                    raise ValueError("Select a supported mode while stopped")
                if mode == self.mode:
                    return {"state": "configured" if action == "config" else "ready", "topic_out": self.outputs}
                if self.session is not None or self.admission is not None:
                    raise RuntimeError("Stop the active test before changing modes")
                self.mode = mode
                self.preview = None
                self.result = {"state": "configured" if action == "config" else "ready", "sent": 0}
            elif action in ("stop", "stop_sending"):
                self._finish("idle", "Stopped by operator")
            elif action == "run_test" or action in self.MOTION:
                if self.closing or self.session is not None or self.admission is not None:
                    raise RuntimeError("Test already running")
                if action == "run_test" and self.mode == "hold":
                    raise ValueError("Use execute_hold with confirm=true")
                if action in self.MOTION and (args.get("confirm") is not True or self.mode != self.MOTION[action]):
                    raise ValueError(f"{action} requires matching mode and confirm=true")
                status = self.servo.info()
                if self.mode != "preview":
                    blocker = self._receiver_blocker(status)
                    if blocker:
                        return {"state": "unavailable", "reason": blocker,
                                "receiver_state": status["state"], "receiver_input_topic": status["input_topic"]}
                if action in self.MOTION:
                    callback = self.completion
                    if callback is None:
                        endpoint = os.environ.get("AGENT_CORE_URL", "https://127.0.0.1:15678").rstrip("/")
                        callback = partial(notify_core, endpoint=endpoint,
                                           context=core_tls_context(endpoint), tool_name=self.PREFIX)
                    admission = AcceptedTeachAction(self.PREFIX)
                now = int(time.time() * 1000)
                if self.mode == "preview":
                    sample = {"actual_tcp": [0, 0, 0, 0, 0, 0, 1], "actual_tcp_stamp_ms": now}
                    self.result = {"state": "preview", "sent": 0, "sample": self._packet(sample, now)}
                else:
                    packet = self._packet(status, now)
                    if self.mode == "micro_z":
                        self._prepare_micro(action, status, packet["values"])
                    else:
                        self.side = status["side"]
                        self.motion_start = None
                        timeout = self.START_TIMEOUT_S if self.mode == "hold" else self.HOLD_S
                        self.deadline = time.monotonic() + timeout
                        self.session = self.servo.thread
                        self.result = {"state": "running", "sent": 0, "side": self.side}
                    if action in self.MOTION:
                        self.callback = callback
                        self.admission = admission
                        self.result.update(action_id=str(admission), action=action)
                        return {**self.result, "action_id": admission, "topic_out": self.outputs}
            elif action not in ("info", self.PREFIX):
                return None
            status = self.servo.info()
            return {**self.result, "mode": self.mode, "topic_out": self.outputs,
                    "receiver": {key: status.get(key) for key in (
                        "enabled", "side", "state", "reason", "command_rejection",
                        "watchdog_reason", "stop_confirmed", "timing", "actual_tcp", "actual_tcp_stamp_ms",
                        "planner_states", "planner_stamp_ms", "global_active", "robot_mode", "powered_mask",
                        "head_check", "head_reason")}}
