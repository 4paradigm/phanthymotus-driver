"""ROS2 publisher wrapper for ``/sony_dualsense/gamepad`` (``motus.gamepad/1``).

Imports ``rclpy`` lazily so the module can be imported and unit-tested offline
without a ROS2 runtime installed.
"""

from __future__ import annotations

import json
import threading
from typing import Callable


from common.teleop_contract import GAMEPAD_FORMAT, GAMEPAD_TOPIC


class GamepadRosPublisher:
    """Publishes ``motus.teleop.command/1`` (``kind: "gamepad"``) UTF-8 JSON on ``/teleop/gamepad``.

    QoS: ``BEST_EFFORT + KEEP_LAST(1) + VOLATILE`` (low-latency teleop stream).
    """

    def __init__(
        self,
        topic: str = GAMEPAD_TOPIC,
        *,
        domain_id: int = 42,
        node_name: str = "sony_dualsense_driver",
        publish_fn: Callable[[str], None] | None = None,
    ) -> None:
        self.topic = topic
        self._domain_id = int(domain_id)
        self._node_name = node_name
        self._publish_fn = publish_fn

        self._lock = threading.Lock()
        self._context = None
        self._node = None
        self._pub = None
        self._string_cls = None
        self._started = False

    @property
    def started(self) -> bool:
        with self._lock:
            return self._started

    def start(self) -> None:
        with self._lock:
            if self._started:
                return
            if self._publish_fn is not None:
                self._started = True
                return

        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from std_msgs.msg import String

        context = Context()
        rclpy.init(context=context, domain_id=self._domain_id)
        node = Node(self._node_name, context=context)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        pub = node.create_publisher(String, self.topic, qos)

        with self._lock:
            self._context = context
            self._node = node
            self._pub = pub
            self._string_cls = String
            self._started = True

    def publish_payload(self, payload: dict) -> str:
        """Serialize ``payload`` as compact UTF-8 JSON and publish it."""
        raw = json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        with self._lock:
            publish_fn = self._publish_fn
            pub = self._pub
            string_cls = self._string_cls

        if publish_fn is not None:
            publish_fn(raw)
        elif pub is not None and string_cls is not None:
            msg = string_cls()
            msg.data = raw
            pub.publish(msg)
        return raw

    def close(self) -> None:
        with self._lock:
            self._started = False
            node = self._node
            context = self._context
            self._pub = None
            self._node = None
            self._context = None
            self._string_cls = None

        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if context is not None:
            try:
                context.shutdown()
            except Exception:
                pass
