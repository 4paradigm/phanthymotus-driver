"""Dynamic `motus.camera_mount/1` from measured Tianyi leg/waist/head joints.

Tianyi's host does not always run a `base_link` TF publisher, while the body
controller continuously publishes `/leg/status`, `/waist/status`, and
`/head/status` (~100 Hz) and the Orbbec head camera publishes `/accel/sample`.

This module interpolates those measured motor angles at each depth frame's
capture timestamp, computes the calibrated ground-projected 4x4 transform
`base_link <- camera_optical`, cross-checks its pitch against the camera IMU
gravity vector, and publishes `motus.camera_mount/1` (`mode="dynamic"`,
`origin="ground_projected"`) before the matching depth frame.
"""
from __future__ import annotations

from collections import deque
import json
import math
import threading
import time
import uuid


# Calibrated on Tianyi 2.0 (2026-12-09) across 5 stationary poses spanning
# leg height 50%..100% and head pitch -24.5 deg..+10 deg (floor std <= 1.5 cm):
#   hip_pitch (motor 51): +0.087 rad (height=0%) .. -0.698 rad (height=100%)
#   z_cam(s) = 1.161 + 0.222 * s   (1.272 m @ 50%, 1.368 m @ 93.3%, 1.383 m @ 100%)
#   pitch_down(rad) = 0.5123 (+29.35 deg) + head_pitch (motor 2, down-positive)
_HIP_LOW_RAD = 0.087
_HIP_HIGH_RAD = -0.698
_CAM_Z_LOW_M = 1.161
_CAM_Z_SPAN_M = 0.222
_CAM_X_M = 0.070
_CAM_Y_M = 0.007
_HEAD_PITCH_OFFSET_RAD = math.radians(29.35)

# Maximum timing tolerance when matching motor status to depth capture stamps.
_MAX_BRACKET_GAP_NS = 200_000_000    # 200 ms between bracketing motor samples
_MAX_HOLD_AGE_NS = 100_000_000       # 100 ms bounded hold at the stream head
_MAX_IMU_PITCH_DIFF_RAD = math.radians(10.0)


def _rot_x(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _matmul3(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


# Optical frame (x right, y down, z forward) -> body frame (x forward, y left, z up).
_OPTICAL_TO_BODY = (
    (0.0, 0.0, 1.0),
    (-1.0, 0.0, 0.0),
    (0.0, -1.0, 0.0),
)


def compute_body_from_camera(
    *,
    hip_pitch: float,
    knee_pitch: float,
    waist_yaw: float,
    waist_pitch: float,
    head_roll: float,
    head_pitch: float,
    head_yaw: float,
) -> list[list[float]]:
    """Compute ground-projected 4x4 `base_link <- camera_optical` from joint angles (rad)."""
    vals = (hip_pitch, knee_pitch, waist_yaw, waist_pitch, head_roll, head_pitch, head_yaw)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
        raise ValueError("non-finite joint angle in camera mount FK")

    # Leg lift fraction s in [0, 1] from calibrated hip encoder endpoints.
    s = (_HIP_LOW_RAD - hip_pitch) / (_HIP_LOW_RAD - _HIP_HIGH_RAD)
    s = max(-0.1, min(1.15, s))
    z_m = _CAM_Z_LOW_M + _CAM_Z_SPAN_M * s

    # Torso pitch residual when waist_pitch does not exactly cancel hip_pitch.
    torso_pitch = waist_pitch + hip_pitch
    pitch_down = _HEAD_PITCH_OFFSET_RAD + head_pitch + torso_pitch
    yaw = waist_yaw + head_yaw

    # Body-frame orientation: yaw (+Z) -> pitch down (+Y) -> roll (+X) -> optical basis.
    rot = _matmul3(
        _matmul3(_rot_z(yaw), _rot_y(pitch_down)),
        _matmul3(_rot_x(head_roll), _OPTICAL_TO_BODY),
    )
    return [
        [rot[0][0], rot[0][1], rot[0][2], _CAM_X_M],
        [rot[1][0], rot[1][1], rot[1][2], _CAM_Y_M],
        [rot[2][0], rot[2][1], rot[2][2], z_m],
        [0.0, 0.0, 0.0, 1.0],
    ]


class _MotorBuffer:
    """Timestamped ring buffer for one motor-status group."""

    def __init__(self, required_ids: tuple[int, ...], maxlen: int = 128):
        self._required = required_ids
        self._samples: deque[tuple[int, dict[int, float]]] = deque(maxlen=maxlen)

    def push(self, stamp_ns: int, positions: dict[int, float]) -> None:
        if type(stamp_ns) is not int or stamp_ns <= 0:
            return
        if not all(mid in positions and math.isfinite(positions[mid]) for mid in self._required):
            return
        entry = {mid: float(positions[mid]) for mid in self._required}
        if self._samples and stamp_ns <= self._samples[-1][0]:
            if stamp_ns == self._samples[-1][0]:
                self._samples[-1] = (stamp_ns, entry)
            return
        self._samples.append((stamp_ns, entry))

    def sample_at(self, stamp_ns: int) -> dict[int, float] | None:
        samples = self._samples
        n = len(samples)
        if n == 0:
            return None
        last_t, last_p = samples[-1]
        if stamp_ns >= last_t:
            if stamp_ns - last_t <= _MAX_HOLD_AGE_NS:
                return dict(last_p)
            return None
        # Bracket interpolation first (scan newest-first since capture stamps
        # are almost always near the stream head).
        if n >= 2 and stamp_ns >= samples[0][0]:
            for idx in range(n - 2, -1, -1):
                ta, pa = samples[idx]
                tb, pb = samples[idx + 1]
                if ta <= stamp_ns <= tb:
                    if tb - ta > _MAX_BRACKET_GAP_NS or tb == ta:
                        return None
                    alpha = (stamp_ns - ta) / float(tb - ta)
                    return {mid: pa[mid] + alpha * (pb[mid] - pa[mid]) for mid in self._required}
        # Bounded head hold for minor arrival skew between camera and body controller.
        if abs(stamp_ns - last_t) <= _MAX_HOLD_AGE_NS:
            return dict(last_p)
        return None


def estimate_accel_pitch_down(linear_acceleration) -> float | None:
    """Estimate downward camera pitch (rad) from an Orbbec optical-frame accel vector."""
    if linear_acceleration is None:
        return None
    ax = linear_acceleration.x
    ay = linear_acceleration.y
    az = linear_acceleration.z
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if not 8.0 <= norm <= 11.5:
        return None  # Reject dynamic acceleration spikes.
    return math.atan2(-az, -ay)


class HeadBodyMountSource:
    """Dynamic `motus.camera_mount/1` publisher driven by live Tianyi joint FK."""

    def __init__(
        self,
        sub_node,
        pub_node,
        topic: str,
        *,
        body_frame: str = "base_link",
        clock_id: str = "host_realtime",
        clock_fn=None,
        joint_source=None,
        accel_source=None,
    ):
        self.topic = topic
        self.body_frame = body_frame
        self.clock_id = clock_id
        self._clock_fn = clock_fn or time.time_ns
        self._joint_source = joint_source
        self._accel_source = accel_source
        self.epoch = uuid.uuid4().hex
        self._lock = threading.Lock()
        self._leg = _MotorBuffer((51, 52))
        self._waist = _MotorBuffer((31, 32))
        self._head = _MotorBuffer((1, 2, 3))
        self._imu_pitch_down: float | None = None
        self._imu_stamp_ns: int = 0
        self._last_status: str = "unavailable"
        self._last_reason: str | None = "waiting for leg/waist/head joint states"
        self._pub = None
        self._subs = []
        self._attach(sub_node, pub_node)

    def _attach(self, sub_node, pub_node) -> None:
        if pub_node is not None:
            try:
                from std_msgs.msg import String
                from rclpy.qos import qos_profile_sensor_data
                self._pub = pub_node.create_publisher(String, self.topic, qos_profile_sensor_data)
            except Exception as exc:
                self._last_reason = f"body mount publisher unavailable: {exc}"
        if sub_node is not None:
            if self._joint_source is None:
                try:
                    from bodyctrl_msgs.msg import MotorStatusMsg
                    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
                    qos = QoSProfile(
                        reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST,
                        depth=10,
                    )
                    self._subs.append(sub_node.create_subscription(
                        MotorStatusMsg, "/leg/status", lambda m: self._on_motors(self._leg, m), qos))
                    self._subs.append(sub_node.create_subscription(
                        MotorStatusMsg, "/waist/status", lambda m: self._on_motors(self._waist, m), qos))
                    self._subs.append(sub_node.create_subscription(
                        MotorStatusMsg, "/head/status", lambda m: self._on_motors(self._head, m), qos))
                except Exception as exc:
                    self._last_reason = f"joint status subscriptions unavailable: {exc}"
            if self._accel_source is None:
                try:
                    from sensor_msgs.msg import Imu
                    from rclpy.qos import qos_profile_sensor_data
                    self._subs.append(sub_node.create_subscription(
                        Imu, "/ob_camera_head/accel/sample", self._on_accel, qos_profile_sensor_data))
                except Exception:
                    pass  # IMU cross-check is advisory; FK still operates without it.

    def _on_motors(self, buf: _MotorBuffer, msg, *, stamp_ns: int | None = None) -> None:
        # Body controller (/leg, /waist, /head) runs on a separate machine whose
        # wall clock can be offset by tens of seconds from the Orin host clock
        # used by Orbbec depth headers. Stamp on Orin host_realtime receipt so
        # motor history shares the exact clock domain as depth frames.
        if stamp_ns is None:
            stamp_ns = int(self._clock_fn())
        positions = {int(s.name): float(s.pos) for s in msg.status}
        with self._lock:
            buf.push(stamp_ns, positions)

    def _on_accel(self, msg, *, stamp_ns: int | None = None) -> None:
        """Estimate camera downward pitch from `/ob_camera_head/accel/sample`.

        Verified on Tianyi 2.0 Orbbec Gemini 330 hardware (optical frame: +x right,
        +y down, +z forward): stationary specific force points UP along (-y, -z),
        so at downward pitch `theta` the accelerometer reads approximately
        `(0, -g*cos(theta), -g*sin(theta))`. Using `atan2(-a.z, -a.y)` preserves
        the full signed quadrant instead of aliasing `asin` when inverted/rolled.
        """
        pitch = estimate_accel_pitch_down(msg.linear_acceleration)
        if pitch is None:
            return
        if stamp_ns is None:
            stamp_ns = int(self._clock_fn())
        with self._lock:
            if self._imu_pitch_down is None:
                self._imu_pitch_down = pitch
            else:
                self._imu_pitch_down = 0.85 * self._imu_pitch_down + 0.15 * pitch
            self._imu_stamp_ns = stamp_ns

    def declaration(self, child_frame: str) -> dict:
        decl = {
            "schema": "motus.camera_mount/1",
            "topic": self.topic,
            "parent_frame": self.body_frame,
            "child_frame": child_frame,
            "mode": "dynamic",
            "length_unit": "m",
            "transform_direction": "body_from_camera",
            "source": "calibrated_joint_fk",
            "version": "tianyi_joint_fk_v1",
            "epoch": self.epoch,
            "accuracy_validated": False,
        }
        if self.body_frame == "base_link":
            decl["origin"] = "ground_projected"
        return decl

    def status(self) -> dict:
        with self._lock:
            return {
                "topic": self.topic,
                "mode": "dynamic",
                "parent_frame": self.body_frame,
                "status": self._last_status,
                "reason": self._last_reason,
                "accuracy_validated": False,
            }

    def compute_packet(self, stamp_ns: int, child_frame: str) -> dict:
        """Build a `motus.camera_mount/1` packet at `stamp_ns` without publishing."""
        packet = self.declaration(child_frame)
        packet.pop("topic", None)
        packet.update(
            stamp_ns=stamp_ns,
            stamp_source="measurement",
            clock_id=self.clock_id,
        )
        if type(stamp_ns) is not int or stamp_ns <= 0 or not child_frame:
            packet.update(status="unavailable", reason="invalid capture stamp or child frame")
            with self._lock:
                self._last_status, self._last_reason = "unavailable", packet["reason"]
            return packet

        if self._joint_source is not None:
            leg = self._joint_source.sample_motor_positions("leg", stamp_ns)
            waist = self._joint_source.sample_motor_positions("waist", stamp_ns)
            head = self._joint_source.sample_motor_positions("head", stamp_ns)
        else:
            with self._lock:
                leg = self._leg.sample_at(stamp_ns)
                waist = self._waist.sample_at(stamp_ns)
                head = self._head.sample_at(stamp_ns)

        if self._accel_source is not None:
            imu_pitch, imu_stamp = self._accel_source()
        else:
            with self._lock:
                imu_pitch = self._imu_pitch_down
                imu_stamp = self._imu_stamp_ns

        missing = [name for name, val in (("leg", leg), ("waist", waist), ("head", head)) if val is None]
        if missing:
            reason = f"missing or stale joint status for {', '.join(missing)}"
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_status, self._last_reason = "unavailable", reason
            return packet

        try:
            matrix = compute_body_from_camera(
                hip_pitch=leg[51],
                knee_pitch=leg[52],
                waist_yaw=waist[31],
                waist_pitch=waist[32],
                head_roll=head[1],
                head_pitch=head[2],
                head_yaw=head[3],
            )
            # Cross-check FK pitch against fresh IMU gravity if available.
            if imu_pitch is not None and abs(stamp_ns - imu_stamp) <= 500_000_000:
                fk_pitch = math.asin(max(-1.0, min(1.0, -matrix[2][2])))
                if abs(fk_pitch - imu_pitch) > _MAX_IMU_PITCH_DIFF_RAD:
                    reason = (
                        f"FK pitch ({math.degrees(fk_pitch):.1f} deg) disagrees with "
                        f"camera IMU ({math.degrees(imu_pitch):.1f} deg)"
                    )
                    packet.update(status="unavailable", reason=reason)
                    with self._lock:
                        self._last_status, self._last_reason = "unavailable", reason
                    return packet
            packet.update(matrix=matrix, status="available", reason=None)
            with self._lock:
                self._last_status, self._last_reason = "available", None
        except Exception as exc:
            reason = str(exc)
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_status, self._last_reason = "unavailable", reason
        return packet

    def publish(self, stamp_ns: int, child_frame: str) -> dict:
        packet = self.compute_packet(stamp_ns, child_frame)
        if self._pub is not None:
            try:
                from std_msgs.msg import String
                out = String()
                out.data = json.dumps(packet, allow_nan=False)
                self._pub.publish(out)
            except Exception as exc:
                packet.update(status="unavailable", reason=f"body mount publish failed: {exc}")
                with self._lock:
                    self._last_status, self._last_reason = "unavailable", packet["reason"]
        return packet
