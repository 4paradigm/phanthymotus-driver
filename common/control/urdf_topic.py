"""Latched ROS 2 URDF topic publisher for motus.control/1 servo drivers.

Provides a standard, ROS-optional helper so any `joint_position` servo driver
can advertise its URDF over a `TRANSIENT_LOCAL` ROS 2 `std_msgs/String` topic
and declare `urdf_topic` inside its `motus.control/1` descriptor. Downstream
generic processors such as ActuCore `ik` then fetch the robot model over DDS
with zero per-robot path configuration.

`rclpy` and `std_msgs` are imported lazily so `common.control` remains testable
on machines without a ROS 2 installation. Because `common/control` is imported
by every driver image, this module stays strictly stdlib-only at import time.
"""

from __future__ import annotations

import hashlib
import logging
from pathlib import Path
from typing import Callable

log = logging.getLogger(__name__)


def qos_latched():
    """Standard ROS 2 latched QoS profile for URDF (/robot_description convention)."""
    try:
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
    except Exception as exc:
        log.warning("rclpy.qos unavailable for latched URDF publisher (%s); falling back to depth=1", exc)
        return 1


class LatchedUrdfPublisher:
    """Publishes a robot's URDF XML once on a latched ROS 2 `std_msgs/String` topic."""

    def __init__(
        self,
        topic: str,
        *,
        urdf_path: str | Path | None = None,
        urdf_getter: Callable[[], str | None] | None = None,
    ):
        self.topic = str(topic or "")
        self._urdf_path = Path(urdf_path) if urdf_path is not None else None
        self._urdf_getter = urdf_getter
        self._publisher = None
        self._published = False
        self._published_hash: str | None = None
        self._last_error: str | None = None

    @property
    def published(self) -> bool:
        return self._published

    @property
    def last_error(self) -> str | None:
        return self._last_error

    def read_urdf(self) -> str:
        """Read URDF XML from the runtime getter first, falling back to `urdf_path`."""
        if self._urdf_getter is not None:
            try:
                xml = self._urdf_getter()
            except Exception:
                xml = None
            if isinstance(xml, str) and xml.strip():
                return xml
        if self._urdf_path is not None:
            try:
                if self._urdf_path.is_file():
                    return self._urdf_path.read_text(encoding="utf-8")
            except OSError:
                pass
        return ""

    def ensure_published(self, node) -> bool:
        """Publish the URDF XML on `node` when not yet published or when its content changes."""
        if not self.topic or node is None or not hasattr(node, "create_publisher"):
            return False
        xml = self.read_urdf()
        if not xml:
            return False
        digest = hashlib.sha256(xml.encode("utf-8")).hexdigest()
        if self._published and self._published_hash == digest:
            return True
        try:
            from std_msgs.msg import String
            if self._publisher is None:
                self._publisher = node.create_publisher(String, self.topic, qos_latched())
            msg = String()
            msg.data = xml
            self._publisher.publish(msg)
            self._published = True
            self._published_hash = digest
            self._last_error = None
            return True
        except Exception as exc:
            self._last_error = f"{type(exc).__name__}: {exc}"
            log.warning("Failed to publish latched URDF on %s: %s", self.topic, self._last_error)
            return False
