"""Leg-odometry stream for the A3 `odom` card (motus.odom/1).

Source: the robot's ``/legged_odometry_node/legged_odometry`` (nav_msgs/Odometry),
the same topic the ``loco`` card reads to confirm relative turns. It arrives far
faster than a card needs, so every reading is buffered and one sample is emitted
per publish interval with the window's mean twist and the newest pose — the
"average, do not pick" rule of README_dev.md "Robot Odometry (motus.odom/1)".

One consumer is ActuCore's ``navi`` card (``actucore/plugins/navi``), which reads
vx/vy/wz from a ``state/odom`` topic for stuck detection and self-motion
compensation.

Only vx/vy/wz are declared. They are the axes this leg odometry is used for
(walking and turning); vz, wx and wy are published as null until they have been
measured against a known trajectory on the robot.

Every sample is stamped with the time this driver received its newest reading,
and the interface says so (``timing.stamp_source: received``), as
tianyi2.0/loco_state.py does. navi ages a sample against its own clock; the
robot's clock may run up to 2 s ahead of the host's, and navi drops a sample
stamped after its own clock. The cost is that a reading delayed in transport
looks as new as its arrival; the robot's own stamp is reported as
``vendor.stamp_skew_ms`` so the clock offset stays observable.

The node states its twist in the odometry frame, not in ``child_frame_id`` as
nav_msgs/Odometry prescribes: passed on unchanged, a walk straight ahead did
not read as forward motion (2026-12-18). So each reading's twist is rotated by
that reading's own yaw into the body frame before the window is averaged. That
this body frame has x forward and y left was checked on the robot the same
day by a strafe and by a walk after a turn, in which the integrated twist
followed the robot's heading; the readings are in ``LegOdometryStream.MEASURED``.
The node's own pose change is not taken as evidence (README_dev.md, "Verifying
``frame``"). The scale was checked against a tape and a full turn on 2026-12-21
and read within about 2%.
"""

from __future__ import annotations

import math
import threading
import time

from common import odom as odom_format

SOURCE_TOPIC = "/legged_odometry_node/legged_odometry"
DECLARED_AXES = ("vx", "vy", "wz")
DEFAULT_RATE_HZ = 10.0
# Above this the publish timer would only replay the vendor stream's own rate.
MAX_RATE_HZ = 50.0
# Readings kept while nothing drains the buffer, e.g. without a publish timer.
MAX_BUFFERED = 50
# The orientation envelope of LocoOdometry.from_odometry in device.py, which
# reads the same orientation through orientation_yaw.
MIN_QUAT_NORM_SQ = 0.9
MAX_QUAT_NORM_SQ = 1.1


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values)


def orientation_yaw(w, x, y, z):
    """Yaw in radians of a quaternion inside the orientation envelope, else None."""
    norm_sq = w * w + x * x + y * y + z * z
    if not MIN_QUAT_NORM_SQ <= norm_sq <= MAX_QUAT_NORM_SQ:
        return None
    return math.atan2(2 * (w * z + x * y), norm_sq - 2 * (y * y + z * z))


class LegOdometryStream:
    """Buffers raw leg-odometry readings; `sample()` drains them into one sample."""

    # What the robot test of 2026-12-18 settled, surfaced by the card's info().
    MEASURED = ("frame=body 已于 2026-12-18 在 A3 真机 a3-016（远征 A3 Ultra）上确认"
                "（左横移 1.03 m 读作左移 1.01 m；右转约 80° 后直行，读数始终为前进）。"
                "2026-12-21 在同一台机器上对照外部基准复核：卷尺量得略多于 3 m 的直走，"
                "位姿读 3.02 m、速度积分 2.99 m；原地转回原朝向的一整圈，转向积分 -353°，"
                "与 360° 相差约 2%。")

    def __init__(self, config=None):
        config = config or {}
        self.enabled = bool(config.get("enabled"))
        try:
            raw_rate = config.get("rate_hz")
            rate_hz = 0.0 if isinstance(raw_rate, bool) else float(raw_rate)
        except (TypeError, ValueError):
            rate_hz = 0.0
        self.rate_hz = (rate_hz if math.isfinite(rate_hz) and 0 < rate_hz <= MAX_RATE_HZ
                        else DEFAULT_RATE_HZ)
        # Stamped at receipt, as tianyi2.0/loco_state.py does, and declared so:
        # navi requires the declaration's `timing` and drops one without it.
        self.interface = odom_format.build_interface(
            provides=list(DECLARED_AXES), rate_hz=self.rate_hz,
            # Legged dead reckoning: good for "how far since a moment ago",
            # useless as an absolute position.
            pose_drift="unbounded", timing={"stamp_source": "received"})
        self._lock = threading.Lock()
        self._burst = []
        self._latest = None
        self._last_sample = None
        self._published = 0
        self._published_ms = None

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
            # Integer arithmetic: a float quotient of the ~1e18 nanosecond count
            # rounds 1 ms off on one stamp in eight.
            source_stamp_ms = (stamp.sec * 1_000_000_000 + stamp.nanosec) // 1_000_000
            frames = (header.frame_id, msg.child_frame_id)
        except (AttributeError, TypeError):
            return False
        if not _finite(*values) or not math.isfinite(source_stamp_ms):
            return False
        vx, vy, vz, wx, wy, wz, x, y, z, w, qx, qy, qz = values
        yaw = orientation_yaw(w, qx, qy, qz)
        if yaw is None:
            return False
        # The twist arrives in the odometry frame; rotate it by the reading's own
        # yaw so vx/vy describe motion relative to the robot, whichever way it faces.
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        body_vx = cos_yaw * vx + sin_yaw * vy
        body_vy = -sin_yaw * vx + cos_yaw * vy
        # Stamp the reading's arrival: it is comparable with the consumer's
        # clock, which the robot's own stamp is not guaranteed to be. Keep that
        # stamp only to report how far the robot's clock sits from ours.
        received_ms = int(time.time() * 1000)
        with self._lock:
            # Unmeasured axes stay None: zero would claim the robot measured no
            # vertical motion, roll rate or pitch rate.
            if len(self._burst) >= MAX_BUFFERED:
                del self._burst[0]
            self._burst.append([body_vx, body_vy, None, None, None, wz])
            self._latest = {"pose": (x, y, z), "yaw": yaw, "twist_odom": (vx, vy, wz),
                            "frame_id": frames[0],
                            "child_frame_id": frames[1],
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
        yaw = latest["yaw"]
        x, y, z = latest["pose"]
        sample = odom_format.build_sample(
            stamp_ms=latest["stamp_ms"],
            twist=odom_format.mean_twist(burst),
            frame=odom_format.BODY_FRAME,
            # The pose is in the node's odometry frame, not in the twist's body
            # frame; name it so a reader need not look in `vendor`.
            pose={"x": x, "y": y, "z": z, "yaw": yaw,
                  "frame_id": latest["frame_id"], "child_frame_id": latest["child_frame_id"]},
            vendor={"source": SOURCE_TOPIC,
                    # How many raw readings the mean came from.
                    "samples": len(burst),
                    # The node's own twist, before it was rotated by `pose.yaw`.
                    "twist_odom": list(latest["twist_odom"]),
                    "stamp_source": "received",
                    # host clock minus robot clock, when the robot's stamp is a
                    # wall clock at all; a boot-relative stamp has no offset.
                    "stamp_skew_ms": (latest["stamp_ms"] - latest["source_stamp_ms"]
                                      if latest["source_stamp_ms"] >= 1_000_000_000_000 else None)})
        with self._lock:
            self._last_sample = sample
            self._published_ms = int(time.time() * 1000)
            self._published += 1
        return sample

    def last_sample(self):
        """The most recent published sample, or None before the first one."""
        with self._lock:
            return self._last_sample

    def stats(self):
        """How many samples were published and how old the newest one is."""
        with self._lock:
            published, published_ms = self._published, self._published_ms
        return {"samples": published,
                "last_sample_ago_ms": None if published_ms is None
                else max(0, int(time.time() * 1000) - published_ms)}
