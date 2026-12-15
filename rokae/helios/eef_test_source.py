"""Canvas-only integration fixture for the local Helios ServoL card."""

import json
import math
import threading
import time

from common.control import rotation
from common.vendor_runtime import action_schema, tool


class EefTestSource:
    PREFIX = "eef_test_source"
    MODES = ("preview", "missing_obs", "stale_obs", "hold", "micro_z")
    LIFT_M = 0.003
    PERIOD_S = 4.0

    def __init__(self, namespace, ros2, servo):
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
        self.result = {"state": "idle", "sent": 0}

    def get_tool(self):
        mode = {"type": "string", "enum": list(self.MODES), "default": "preview", "title": "测试模式"}
        schema = action_schema({
            "start": ([], "Prepare the source without sending commands"),
            "stop": ([], "Stop publishing immediately"),
            "stop_sending": ([], "停止发送：取消测试和预览，仅停止源卡发包，不确认机械臂停稳"),
            "info": ([], "Inspect the last packet and receiver status"),
            "run_test": ([], "micro_z 只预览；hold 会进入 ServoL"),
            "execute_micro_z": ([], "已确认现场净空和急停：执行一次 world +Z 3 mm 往返"),
        }, {"mode": mode})
        for action in ("start", "stop", "info"):
            schema["x-action-params"].pop(action)
        schema.update({"x-is-dangerous": True,
                       "x-hooks": {key: {"action": "stop"} for key in
                                   ("on_interrupt_motion", "on_interrupt_all")}})
        definition = tool(self.PREFIX, "actuator", "末端联调：预览、时间戳拒绝、保持或单次 3 mm 微动。",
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
        self.dispatch("stop", {})
        if self.node is not None:
            self.ros2.executor_core.remove_node(self.node)
            self.node.destroy_node()
            self.node = None

    def _finish(self, state, reason):
        self.preview = None
        self.session = None
        self.result.update(state=state, reason=reason)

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
        self.deadline = now + 2.0
        self.result = {"state": "running", "sent": 0, "side": side, "peak_actual_mm": 0.0}

    def _micro_target(self, packet, status, now):
        actual = packet["values"]
        if (now - self.last_tick > 0.12 or status.get("command_rejection")
                or math.dist(actual[:3], self.last_target[:3]) > 0.001
                or rotation.angle_between(actual[3:], self.origin[3:]) > math.radians(1)):
            raise ValueError("Micro test timing, admission or tracking fault")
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
                    if self.mode == "micro_z" and self.motion_start is None:
                        self._finish("error", "Servo did not enter running state")
                    else:
                        self._finish("completed", "End of stream")
                    return
                status = self.servo.info()
                if (self.servo.thread is not self.session or status["side"] != self.side
                        or status["input_topic"] != self.topic or not status["enabled"]
                        or status["state"] not in ("waiting", "running") or self.servo.cancelled.is_set()):
                    self._finish("error", "Servo session changed or stopped")
                    return
                packet = self._packet(status, int(time.time() * 1000))
                if self.mode == "micro_z":
                    self._micro_target(packet, status, now)
                self.publish(json.dumps(packet, allow_nan=False))
                self.seq += 1
                self.result.update(last_packet=packet, sent=self.result["sent"] + 1)
            except Exception as exc:
                self._finish("error", str(exc))

    def dispatch(self, action, args):
        with self.lock:
            if action in ("config", "start"):
                mode = args.get("mode", self.mode)
                if mode not in self.MODES or self.session is not None:
                    raise ValueError("Select a supported mode while stopped")
                self.mode = mode
                self.preview = None
                self.result = {"state": "configured" if action == "config" else "ready", "sent": 0}
            elif action in ("stop", "stop_sending"):
                self._finish("idle", "Stopped by operator")
            elif action in ("run_test", "execute_micro_z"):
                if action == "execute_micro_z" and self.mode != "micro_z":
                    raise ValueError("Select micro_z and preview first")
                if self.session is not None:
                    raise RuntimeError("Test already running")
                status = self.servo.info()
                now = int(time.time() * 1000)
                if self.mode == "preview":
                    sample = {"actual_tcp": [0, 0, 0, 0, 0, 0, 1], "actual_tcp_stamp_ms": now}
                    self.result = {"state": "preview", "sent": 0, "sample": self._packet(sample, now)}
                else:
                    if (not status["enabled"] or status["input_topic"] != self.topic
                            or status["state"] != "waiting" or self.servo.thread is None
                            or self.servo.cancelled.is_set()):
                        return {"state": "unavailable", "reason": "Connect and start servo_eef first"}
                    packet = self._packet(status, now)
                    if self.mode == "micro_z":
                        self._prepare_micro(action, status, packet["values"])
                    else:
                        self.side = status["side"]
                        self.deadline = time.monotonic() + 2.0
                        self.session = self.servo.thread
                        self.result = {"state": "running", "sent": 0, "side": self.side}
            elif action not in ("info", self.PREFIX):
                return None
            status = self.servo.info()
            return {**self.result, "mode": self.mode, "topic_out": self.outputs,
                    "receiver": {key: status.get(key) for key in (
                        "enabled", "side", "state", "reason", "command_rejection",
                        "watchdog_reason", "stop_confirmed", "actual_tcp")}}
