"""Leg-odometry stream for the A3 `odom` card (motus.odom/1).

Source: the robot's ``/legged_odometry_node/legged_odometry`` (nav_msgs/Odometry),
the same topic the ``loco`` card reads to confirm relative turns. It arrives far
faster than a card needs, so every reading is buffered and one sample is emitted
per publish interval with the window's mean twist and the newest pose — the
"average, do not pick" rule of README_dev.md "Robot Odometry (motus.odom/1)".

The consumer this is shaped for is ActuCore's ``navi`` card
(``actucore/plugins/navi``): it reads vx/vy/wz from a ``state/odom`` topic for
stuck detection and self-motion compensation, and judges each sample's age by
``stamp_ms`` against its own clock.

Only vx/vy/wz are declared. They are the axes this leg odometry is used for
(walking and turning); vz, wx and wy are published as null until they have been
measured against a known trajectory on the robot.
"""

from __future__ import annotations

import math
import threading
import time

from common import odom as odom_format

SOURCE_TOPIC = "/legged_odometry_node/legged_odometry"
AXES = ("vx", "vy", "wz")
DEFAULT_RATE_HZ = 10.0
# Same orientation envelope as LocoOdometry.from_odometry in device.py.
MIN_QUAT_NORM_SQ = 0.9
MAX_QUAT_NORM_SQ = 1.1
# A robot stamp below this is a boot-relative clock, not a wall clock.
MIN_WALL_CLOCK_MS = 1_000_000_000_000


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values)


class LegOdometryStream:
    """Buffers raw leg-odometry readings; `sample()` drains them into one sample."""

    def __init__(self, config=None):
        config = config or {}
        self.enabled = bool(config.get("enabled"))
        rate_hz = float(config.get("rate_hz") or 0)
        self.rate_hz = rate_hz if rate_hz > 0 else DEFAULT_RATE_HZ
        self.interface = odom_format.build_interface(
            provides=list(AXES), rate_hz=self.rate_hz,
            # Legged dead reckoning: good for "how far since a moment ago",
            # useless as an absolute position.
            pose_drift="unbounded",
            # stamp_ms is the host receive time. navi trusts a declared stamp
            # against its own clock and drops future-stamped samples, and the
            # robot's clock is not known to be synchronised with the host.
            timing={"stamp_source": "received"})
        self._lock = threading.Lock()
        self._burst = []
        self._latest = None
        self._last_sample = None

    def collect(self, msg) -> bool:
        """Record one nav_msgs/Odometry message; False when it cannot be trusted.

        A disabled stream records nothing: the loco card alone keeps the shared
        subscription arriving, and nothing would drain the buffer.
        """
        if not self.enabled:
            return False
        try:
            twist, pose, header = msg.twist.twist, msg.pose.pose, msg.header
            lin, ang = twist.linear, twist.angular
            pos, q = pose.position, pose.orientation
            values = (lin.x, lin.y, lin.z, ang.x, ang.y, ang.z,
                      pos.x, pos.y, pos.z, q.w, q.x, q.y, q.z)
            stamp = header.stamp
            source_stamp_ms = (stamp.sec * 1_000_000_000 + stamp.nanosec) / 1e6
        except AttributeError:
            return False
        if not _finite(*values) or not math.isfinite(source_stamp_ms):
            return False
        vx, vy, vz, wx, wy, wz, x, y, z, w, qx, qy, qz = values
        norm_sq = w * w + qx * qx + qy * qy + qz * qz
        if not MIN_QUAT_NORM_SQ <= norm_sq <= MAX_QUAT_NORM_SQ:
            return False
        received_ms = int(time.time() * 1000)
        with self._lock:
            # Unmeasured axes stay None: zero would claim the robot measured no
            # vertical motion, roll rate or pitch rate.
            self._burst.append([vx, vy, None, None, None, wz])
            self._latest = {"pose": (x, y, z), "q": (w, qx, qy, qz), "norm_sq": norm_sq,
                            "frame_id": header.frame_id,
                            "child_frame_id": msg.child_frame_id,
                            "stamp_ms": received_ms, "source_stamp_ms": source_stamp_ms}
        return True

    def sample(self):
        """One motus.odom/1 sample from the readings since the last call, or None.

        None means no reading arrived in the window: the stream has stopped,
        which a consumer must see as silence rather than as a robot standing still.
        """
        with self._lock:
            burst, self._burst = self._burst, []
            latest = self._latest
        if not burst or latest is None:
            return None
        w, qx, qy, qz = latest["q"]
        norm_sq = latest["norm_sq"]
        yaw = math.atan2(2 * (w * qz + qx * qy), norm_sq - 2 * (qy * qy + qz * qz))
        x, y, z = latest["pose"]
        # The robot's own stamp is reported for diagnostics only: how far its
        # clock sits from ours is worth knowing before anyone quotes it.
        source_ms = latest["source_stamp_ms"]
        if source_ms >= MIN_WALL_CLOCK_MS:
            clock = {"source_stamp_ms": source_ms,
                     "stamp_skew_ms": latest["stamp_ms"] - source_ms}
        else:
            clock = {"source_stamp_ms": None, "stamp_skew_ms": None}
        self._last_sample = odom_format.build_sample(
            stamp_ms=latest["stamp_ms"],
            twist=odom_format.mean_twist(burst),
            frame=odom_format.BODY_FRAME,
            pose={"x": x, "y": y, "z": z, "yaw": yaw},
            vendor={"source": SOURCE_TOPIC,
                    "frame_id": latest["frame_id"],
                    "child_frame_id": latest["child_frame_id"],
                    # How many raw readings the mean came from.
                    "samples": len(burst),
                    "stamp_source": "received",
                    **clock})
        return self._last_sample

    def last_sample(self):
        """The most recent published sample, or None before the first one."""
        with self._lock:
            return self._last_sample
