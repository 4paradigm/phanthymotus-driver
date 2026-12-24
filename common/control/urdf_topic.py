"""Latched ROS 2 URDF topic publisher for motus.control/1 servo drivers.

Provides a standard, ROS-optional helper so any `joint_position` servo driver
can advertise its URDF over a `TRANSIENT_LOCAL` ROS 2 `std_msgs/String` topic
and declare `urdf_topic` inside its `motus.control/1` descriptor. Downstream
generic processors such as ActuCore `ik` then fetch the robot model over DDS
with zero per-robot path configuration.

`rclpy` and `std_msgs` are imported lazily so `common.control` remains testable
on machines without a ROS 2 installation.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Callable

log = logging.getLogger(__name__)


def qos_latched():
    """Standard ROS 2 latched QoS profile for URDF (/robot_description convention).

    Raises RuntimeError if rclpy.qos cannot construct a TRANSIENT_LOCAL profile
    so callers never silently degrade to a volatile depth-1 publisher that
    late-joining subscribers (e.g. ActuCore `ik`) cannot receive.
    """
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
        raise RuntimeError(f"无法构建 ROS 2 TRANSIENT_LOCAL 持久化 QoS：{exc}") from exc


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
        self._last_publish_mono = 0.0
        self._last_warn_mono = 0.0
        self._cached_xml: str = ""

    @property
    def published(self) -> bool:
        return self._published

    def reset(self) -> None:
        """Clear latched publisher state after the owning ROS node is destroyed."""
        self._publisher = None
        self._published = False
        self._last_publish_mono = 0.0
        self._last_warn_mono = 0.0
        self._cached_xml: str = ""

    def read_urdf(self) -> str:
        """Read URDF XML from the runtime getter first, falling back to `urdf_path`.

        Caches file-backed XML after the first successful read so periodic
        `republish_if_stale` refreshes avoid repeated disk I/O.
        """
        if self._urdf_getter is not None:
            try:
                xml = self._urdf_getter()
            except Exception:
                xml = None
            if isinstance(xml, str) and xml.strip():
                self._cached_xml = xml
                return xml
        if self._cached_xml:
            return self._cached_xml
        if self._urdf_path is not None:
            try:
                if self._urdf_path.is_file():
                    text = self._urdf_path.read_text(encoding="utf-8")
                    if text.strip():
                        self._cached_xml = text
                        return self._cached_xml
            except OSError:
                pass
        return ""

    def ensure_published(self, node, *, force: bool = False) -> bool:
        """Idempotently publish the URDF XML on `node`. Returns True if published.

        Pass `force=True` to republish on the existing publisher (e.g. after a
        transport/bridge restart so late-joining subscribers receive the latch).
        """
        if self._published and not force:
            return True
        if not self.topic or node is None or not hasattr(node, "create_publisher"):
            return False
        xml = self.read_urdf()
        if not xml:
            return False
        now_mono = time.monotonic()
        try:
            from std_msgs.msg import String
            if self._publisher is None:
                self._publisher = node.create_publisher(String, self.topic, qos_latched())
            msg = String()
            msg.data = xml
            result = self._publisher.publish(msg)
            if result is False:
                self._published = False
                if (now_mono - self._last_warn_mono) >= 5.0:
                    self._last_warn_mono = now_mono
                    log.warning(
                        "LatchedUrdfPublisher publish returned False on %s; will retry",
                        self.topic,
                    )
                return False
            self._published = True
            self._last_publish_mono = now_mono
            return True
        except Exception as exc:
            self._published = False
            if (now_mono - self._last_warn_mono) >= 5.0:
                self._last_warn_mono = now_mono
                log.warning("LatchedUrdfPublisher failed on %s: %s", self.topic, exc)
            return False

    def republish_if_stale(self, node, *, interval_s: float = 5.0) -> bool:
        """Publish initially, or refresh the latch if `interval_s` elapsed since last publish."""
        if not self._published:
            return self.ensure_published(node, force=False)
        if interval_s > 0.0 and (time.monotonic() - self._last_publish_mono) >= interval_s:
            return self.ensure_published(node, force=True)
        return True
