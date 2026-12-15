"""Canvas-only integration fixture for the local Helios ServoL card."""

import json
import math
import threading
import time

from common.control import rotation
from common.vendor_runtime import action_schema, tool


class EefTestSource:
    PREFIX = "eef_test_source"
    MODES = ("preview", "missing_obs", "stale_obs", "hold")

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
        self.result = {"state": "idle", "sent": 0}

    def get_tool(self):
        mode = {"type": "string", "enum": list(self.MODES), "default": "preview", "title": "测试模式"}
        schema = action_schema({
            "start": ([], "Prepare the source without sending commands"),
            "stop": ([], "Stop publishing immediately"),
            "info": ([], "Inspect the last packet and receiver status"),
            "run_test": ([], "Run one bounded test; hold can engage ServoL"),
        }, {"mode": mode})
        for action in ("start", "stop", "info"):
            schema["x-action-params"].pop(action)
        schema.update({"x-is-dangerous": True,
                       "x-hooks": {key: {"action": "stop"} for key in
                                   ("on_interrupt_motion", "on_interrupt_all")}})
        definition = tool(self.PREFIX, "actuator", "末端联调：预览、时间戳拒绝或保持实测位姿 2 秒后断流。",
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

    def _tick(self):
        with self.lock:
            if self.session is None:
                return
            try:
                if time.monotonic() >= self.deadline:
                    self._finish("completed", "End of stream")
                    return
                status = self.servo.info()
                if (self.servo.thread is not self.session or status["side"] != self.side
                        or status["input_topic"] != self.topic or not status["enabled"]
                        or status["state"] not in ("waiting", "running") or self.servo.cancelled.is_set()):
                    self._finish("error", "Servo session changed or stopped")
                    return
                packet = self._packet(status, int(time.time() * 1000))
                # Only echo current feedback; never replay a stored absolute target.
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
                self.result = {"state": "configured" if action == "config" else "ready", "sent": 0}
            elif action == "stop":
                self._finish("idle", "Stopped by operator")
            elif action == "run_test":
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
                    self._packet(status, now)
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
