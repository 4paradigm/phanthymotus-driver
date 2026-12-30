"""Motus joints sensor and its matching original ROKAE URDF resource."""

from __future__ import annotations

import json
import os
import threading
import time
from contextlib import ExitStack

from common.vendor_runtime import tool
from .feedback import FeedbackClient, ScopeFeedbackClient, positive_number, validate_url
from .model import fetch_model


class HeliosJoints:
    PREFIX = "joints"

    def __init__(self, config, namespace="rokae_helios", ros2=None, client=None, scope_client=None,
                 *, on_state_url_change=None):
        self._config = config
        self._ros2 = ros2
        self._node = None
        self._running = False
        self._publishers = []
        self._lock = threading.RLock()
        self._hz = positive_number(config.get("publish_hz", 10), "publish_hz")
        if self._hz > 30:
            raise ValueError("publish_hz must not exceed 30; iNex feedback is approximately 10 Hz")
        self._default_url = os.getenv("HELIOS_STATE_URL") or config.get("state_url")
        self._on_state_url_change = on_state_url_change
        self._state_url_pinned = False
        self.client = client or self._new_client(self._default_url)
        self.scope_client = scope_client or self._new_client(self.client.url, scope=True)
        # One output only: the skeleton message already carries per-joint q, dq
        # and torques, so a separate status topic would duplicate it.
        self._topics = [{"topic": f"/{namespace}/state/joints", "format": "sensor/skeleton"}]
        self._model_lock = threading.Lock()
        self._model_client = None
        self._urdf = None

    def _new_client(self, url, *, scope=False):
        cls = ScopeFeedbackClient if scope else FeedbackClient
        return cls(url, stale_timeout_s=self._config.get("stale_timeout_s", 1),
                              reconnect_delay_s=self._config.get("reconnect_delay_s", 1),
                              connect_timeout_s=self._config.get("connect_timeout_s", 3))

    def get_tools(self):
        sensor = tool("joints", "sensor", "Helios-2.1 实时关节骨架：双臂、躯干、头部共 20 轴；每轴含角度(rad)、速度、电机反馈力矩与模型重力矩(Nm)；只读，约 10 Hz。",
                      topic_out=self._topics)
        sensor["configSchema"] = {"type": "object", "properties": {
            "state_url": {"type": "string", "scope": "shared", "x-sensitive": True,
                          "description": "关节、模型和急停共用的 iNex WebSocket 地址（输入 default 恢复部署配置）"},
        }}
        return [sensor, tool("model", "resource", "珞石 Helios-2.1 原厂 20 轴 URDF 骨架模型")]

    def start(self):
        with self._lock:
            if self._node is not None:
                return
            if self._ros2 is not None:
                from rclpy.node import Node
                from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
                from std_msgs.msg import String
                node = Node("helios_joints", context=self._ros2.ctx_core)
                try:
                    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                    self._publishers = [node.create_publisher(String, t["topic"], qos) for t in self._topics]
                    self._message_type = String
                    node.create_timer(1 / self._hz, self._publish)
                    self._ros2.executor_core.add_node(node)
                    self._node = node
                except Exception:
                    self._publishers = []
                    node.destroy_node()
                    raise
            self._start_feedback()

    def _start_feedback(self):
        self.client.start()
        self.scope_client.start()
        self._running = True

    def _stop_feedback(self):
        self._running = False
        self.client.stop()
        self.scope_client.stop()

    def stop(self):
        with self._lock:
            self._stop_feedback()
            if self._node is not None:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = None
            self._publishers = []

    def pin_state_url(self, expected_url, *, client=None):
        """Keep the model, feedback and command destination on the same robot."""
        with self._lock:
            if (self._state_url_pinned or self.client.url != expected_url
                    or (client is not None and self.client is not client)):
                raise RuntimeError("state endpoint changed or already in use by arm_servo")
            self._state_url_pinned = True

    def unpin_state_url(self):
        with self._lock:
            self._state_url_pinned = False

    def model_xml(self) -> str:
        # Serialize downloads without blocking feedback. A reconfiguration can
        # replace the client, even if the URL later changes back to its old value.
        with self._model_lock:
            client = self.client
            if self._model_client is not client:
                model = fetch_model(client.url, self._config.get("connect_timeout_s", 3))
                with self._lock:
                    if self.client is not client:
                        raise RuntimeError("state endpoint changed while reading model; retry")
                    self._urdf, self._model_client = model, client
            return self._urdf

    def feedback_snapshot(self) -> dict:
        """Internal use only. Never publish the state endpoint on the bus."""
        client = self.client
        return {**client.snapshot(), "state_url": client.url}

    def payload(self):
        snap = self.client.snapshot()
        scope = self.scope_client.snapshot()
        torques = {j["name"]: j for j in scope["torques"]} if scope["available"] and snap["available"] else {}
        joints = [{**j, **{k: v for k, v in torques.get(j["name"], {}).items() if k != "name"}}
                  for j in snap["joints"]]
        torque_status = {k: v for k, v in scope.items() if k != "torques"}
        torque_status.update({"unit": "Nm", "source_topic": "joint/scope",
                              "feedback_source": "motor_torque", "gravity_source": "robot_model",
                              "physical_validity_verified": False})
        message = {"online": "实时关节数据正常", "idle": "状态订阅已停止",
                   "reconnecting": "连接中或已断线，正在重连", "waiting": "已连接，等待有效关节数据",
                   "stale": "关节数据过期", "invalid": "收到无效关节数据"}[snap["state"]]
        return {**snap, "joints": joints, "torque_status": torque_status, "message": message,
                "stamp_ms": snap["received_at_ms"],
                "timestamp_ms": int(time.time() * 1000), "angle_unit": "rad"}

    def _publish(self):
        with self._lock:
            for publisher in self._publishers:
                msg = self._message_type()
                msg.data = json.dumps(self.payload(), ensure_ascii=False, allow_nan=False)
                publisher.publish(msg)

    def _configure_state_url(self, value, staged, retired, *, start):
        if value is None:
            return
        if not isinstance(value, str):
            raise ValueError("state_url must be a string")
        value = value.strip()
        if not value:
            return
        url = validate_url(self._default_url if value == "default" else value)
        if url == self.client.url:
            return
        if self._state_url_pinned:
            raise RuntimeError("stop arm_servo before changing the state endpoint")
        replacement = (self._new_client(url), self._new_client(url, scope=True))
        running = self._running or start
        if running:
            for client in replacement:
                staged.callback(client.stop)
                client.start()
        previous = (self.client, self.scope_client)
        if self._on_state_url_change is not None:
            previous += tuple(self._on_state_url_change(url, staged))
        self.client, self.scope_client = replacement
        self._running = running
        staged.pop_all()
        for client in reversed(previous):
            retired.callback(client.stop)

    def dispatch(self, action, args):
        name = args.get("_tool_name", action)
        if name == "model":
            return {"urdf": self.model_xml(), "display_name": "珞石 Helios-2.1"}
        if name != "joints":
            return None
        if action in ("start", "config"):
            # Join workers only after releasing both publishers' locks. ExitStack
            # runs every stop even if a client fails, then propagates the failure.
            with ExitStack() as retired, ExitStack() as staged, self._lock:
                starting = action == "start"
                self._configure_state_url(args.get("state_url"), staged, retired, start=starting)
                if starting and not self._running:
                    self._start_feedback()
                return {"state": "running" if starting else "configured", "topic_out": self._topics}
        with self._lock:
            if action in ("info", "joints"):
                return self.get_tools()[0]
            if action == "stop":
                self._stop_feedback()
                self._publish()  # Explicit idle + empty joints, never an invented zero pose.
                return {"state": "idle", "topic_out": self._topics}
            raise ValueError(f"unsupported joints action: {action}")
