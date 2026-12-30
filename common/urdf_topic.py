"""Latched ROS 2 URDF topic publisher for motus.control/1 servo drivers.

Provides a standard, ROS-optional helper so any ``joint_position`` servo driver
can advertise its verified runtime URDF over a ``TRANSIENT_LOCAL`` ROS 2
``std_msgs/String`` topic and declare ``urdf_topic`` inside its
``motus.control/1`` descriptor. Upstream generic processors such as ActuCore
``spatial_action_sequence`` then fetch the robot model over DDS with zero
per-robot path configuration.

``rclpy`` and ``std_msgs`` are imported lazily so ``common.urdf_topic`` stays
stdlib-only at import time and testable on machines without ROS 2.
"""

from __future__ import annotations

import hashlib
import threading
from typing import Callable


def _qos_latched():
    """Standard ROS 2 latched QoS profile for URDF (/robot_description convention)."""
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class LatchedUrdfPublisher:
    """Publishes a robot's verified runtime URDF XML on a latched ROS 2 ``std_msgs/String`` topic."""

    def __init__(
        self,
        topic: str,
        *,
        urdf_getter: Callable[[], str | None],
    ):
        self.topic = str(topic or "")
        self._urdf_getter = urdf_getter
        self._lock = threading.Lock()
        self._publisher = None
        self._published = False
        self._published_hash: str | None = None
        self._last_error: str | None = None

    @property
    def published(self) -> bool:
        with self._lock:
            return self._published

    @property
    def last_error(self) -> str | None:
        with self._lock:
            return self._last_error

    def read_urdf(self) -> str:
        try:
            xml = self._urdf_getter()
        except Exception as exc:
            err = str(exc).encode("unicode_escape").decode("ascii")[:300]
            with self._lock:
                self._last_error = err
            return ""
        return xml if isinstance(xml, str) and xml.strip() else ""

    def ensure_published(self, node) -> bool:
        """Publish the URDF once (or on hash change). Intended for start/info lifecycle calls, not hot loops."""
        if not self.topic or node is None or not hasattr(node, "create_publisher"):
            return False
        xml = self.read_urdf()
        if not xml:
            return False
        digest = hashlib.sha256(xml.encode("utf-8")).hexdigest()
        with self._lock:
            if self._published and self._published_hash == digest:
                return True
            pub = self._publisher
        try:
            from std_msgs.msg import String
            if pub is None:
                pub = node.create_publisher(String, self.topic, _qos_latched())
            msg = String()
            msg.data = xml
            pub.publish(msg)
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"
            with self._lock:
                if err != self._last_error:
                    safe_err = err.encode("unicode_escape").decode("ascii")[:300]
                    print(
                        f"[LatchedUrdfPublisher] failed to publish {self.topic}: {safe_err}",
                        flush=True,
                    )
                self._last_error = err
            return False
        with self._lock:
            if self._publisher is None:
                self._publisher = pub
            self._published = True
            self._published_hash = digest
            self._last_error = None
            return True

    def destroy(self, node) -> None:
        """Destroy the underlying ROS 2 publisher if created."""
        with self._lock:
            pub = self._publisher
            self._publisher = None
            self._published = False
            self._published_hash = None
        if pub is not None and node is not None and hasattr(node, "destroy_publisher"):
            try:
                node.destroy_publisher(pub)
            except Exception:
                pass
