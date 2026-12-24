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

# Official Tianyi 2.0 CAD head-to-camera kinematic chain relative to `torso_link`
# (where `shoulder_pitch_{l,r}_joint` sits at z = -0.02 m, matching `tianyi2_model.urdf`):
#   torso_link -> head_yaw_joint:  (-0.002, 0.0, 0.16787) m  (0.56508 - 0.37721 - 0.02)
#   head_yaw_link -> head_pitch_joint: (0.01455, 0.0, 0.0304) m, static pitch +0.2618 rad (15 deg)
#   head_roll_link -> camera_head_link: (0.075288, 0.010935, 0.07441) m
# Total downward pitch at head_pitch=0 keeps the live-calibrated `_HEAD_PITCH_OFFSET_RAD` (29.35 deg,
# within 0.65 deg of CAD 30.0 deg) while matching the exact CAD translation chain.
_TORSO_TO_HEAD_YAW_XYZ_M = (-0.002, 0.0, 0.16787)
_HEAD_YAW_TO_PITCH_XYZ_M = (0.01455, 0.0, 0.0304)
_HEAD_PITCH_STATIC_RAD = 0.2618
_HEAD_TO_CAM_XYZ_M = (0.075288, 0.010935, 0.07441)

# Maximum timing tolerance when matching motor status to depth capture stamps.
_MAX_BRACKET_GAP_NS = 200_000_000    # 200 ms between bracketing motor samples
_MAX_HOLD_AGE_NS = 100_000_000       # 100 ms bounded hold at the stream head
_MAX_IMU_PITCH_DIFF_RAD = math.radians(10.0)

# Motor IDs shared by body-mount FK and torso-mount IMU gravity cross-check.
_HIP_PITCH_ID = 51
_KNEE_PITCH_ID = 52
_WAIST_YAW_ID = 31
_WAIST_PITCH_ID = 32
_HEAD_ROLL_ID = 1
_HEAD_PITCH_ID = 2
_HEAD_YAW_ID = 3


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


def compute_torso_from_camera(
    *,
    head_roll: float,
    head_pitch: float,
    head_yaw: float,
    cam_xyz_in_head: tuple[float, float, float] = _HEAD_TO_CAM_XYZ_M,
    pitch_offset_rad: float = _HEAD_PITCH_OFFSET_RAD,
) -> list[list[float]]:
    """Compute 4x4 `torso_link <- camera_optical` from live head joints (rad).

    Follows Tianyi 2.0's official CAD head chain (`torso_link` -> `head_yaw_joint`
    at `(-0.002, 0, +0.16787)` -> `head_pitch_joint` at `(+0.01455, 0, +0.0304)` with
    15° static tilt -> `head_roll_joint` -> camera mount offset `cam_xyz_in_head` with
    total downward pitch `pitch_offset_rad`). Independent of leg lift and waist
    joints, matching `arm_servo`'s `torso_link` and `resource/tianyi2_model.urdf`.
    """
    vals = (head_roll, head_pitch, head_yaw, pitch_offset_rad, *cam_xyz_in_head)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
        raise ValueError("non-finite value in torso camera mount FK")

    # Official Tianyi 2.0 CAD head kinematic chain:
    #   T_torso_yaw   = trans(_TORSO_TO_HEAD_YAW_XYZ_M) @ R_z(head_yaw)
    #   T_yaw_pitch   = trans(_HEAD_YAW_TO_PITCH_XYZ_M) @ R_y(_HEAD_PITCH_STATIC_RAD + head_pitch)
    #   T_pitch_roll  = R_x(head_roll)
    #   T_roll_cam    = trans(cam_xyz_in_head) @ R_y(pitch_offset_rad - _HEAD_PITCH_STATIC_RAD) @ _OPTICAL_TO_BODY
    r_yaw = _rot_z(head_yaw)
    r_pitch_roll = _matmul3(_rot_y(_HEAD_PITCH_STATIC_RAD + head_pitch), _rot_x(head_roll))
    r_head = _matmul3(r_yaw, r_pitch_roll)

    px, py, pz = _HEAD_YAW_TO_PITCH_XYZ_M
    cx, cy, cz = float(cam_xyz_in_head[0]), float(cam_xyz_in_head[1]), float(cam_xyz_in_head[2])
    # Point of head_pitch_joint in torso_link
    p_pitch_x = _TORSO_TO_HEAD_YAW_XYZ_M[0] + r_yaw[0][0] * px + r_yaw[0][1] * py + r_yaw[0][2] * pz
    p_pitch_y = _TORSO_TO_HEAD_YAW_XYZ_M[1] + r_yaw[1][0] * px + r_yaw[1][1] * py + r_yaw[1][2] * pz
    p_pitch_z = _TORSO_TO_HEAD_YAW_XYZ_M[2] + r_yaw[2][0] * px + r_yaw[2][1] * py + r_yaw[2][2] * pz
    # Camera optical origin in torso_link
    tx = p_pitch_x + r_head[0][0] * cx + r_head[0][1] * cy + r_head[0][2] * cz
    ty = p_pitch_y + r_head[1][0] * cx + r_head[1][1] * cy + r_head[1][2] * cz
    tz = p_pitch_z + r_head[2][0] * cx + r_head[2][1] * cy + r_head[2][2] * cz

    # Camera optical orientation in torso_link
    r_cam_in_head = _matmul3(_rot_y(pitch_offset_rad - _HEAD_PITCH_STATIC_RAD), _OPTICAL_TO_BODY)
    rot = _matmul3(r_head, r_cam_in_head)
    return [
        [rot[0][0], rot[0][1], rot[0][2], tx],
        [rot[1][0], rot[1][1], rot[1][2], ty],
        [rot[2][0], rot[2][1], rot[2][2], tz],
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
        if not self._samples:
            return None
        items = list(self._samples)
        # Bracket interpolation first.
        for (ta, pa), (tb, pb) in zip(items, items[1:]):
            if ta <= stamp_ns <= tb:
                if tb - ta > _MAX_BRACKET_GAP_NS or tb == ta:
                    return None
                alpha = (stamp_ns - ta) / float(tb - ta)
                return {mid: pa[mid] + alpha * (pb[mid] - pa[mid]) for mid in self._required}
        # Bounded head hold for minor arrival skew between camera and body controller.
        last_t, last_p = items[-1]
        if abs(stamp_ns - last_t) <= _MAX_HOLD_AGE_NS:
            return dict(last_p)
        return None


class HeadBodyMountSource:
    """Dynamic `motus.camera_mount/1` publisher driven by live Tianyi joint FK."""

    def __init__(
        self,
        sub_node,
        pub_node,
        topic: str,
        *,
        body_frame: str = "base_link",
        torso_topic: str = "",
        torso_frame: str = "torso_link",
        torso_cam_xyz: tuple[float, float, float] | None = None,
        torso_pitch_offset_rad: float | None = None,
        torso_accuracy_validated: bool = False,
        clock_id: str = "host_realtime",
        clock_fn=None,
    ):
        self.topic = topic
        self.body_frame = body_frame
        self.torso_topic = str(torso_topic or "").strip()
        self.torso_frame = str(torso_frame or "torso_link").strip() or "torso_link"
        self._torso_accuracy_validated = bool(torso_accuracy_validated)
        self._torso_cam_xyz = (
            (float(torso_cam_xyz[0]), float(torso_cam_xyz[1]), float(torso_cam_xyz[2]))
            if torso_cam_xyz is not None and len(torso_cam_xyz) == 3
            else _HEAD_TO_CAM_XYZ_M
        )
        self._torso_pitch_offset_rad = (
            float(torso_pitch_offset_rad)
            if torso_pitch_offset_rad is not None
            else _HEAD_PITCH_OFFSET_RAD
        )
        self.clock_id = clock_id
        self._clock_fn = clock_fn or time.time_ns
        self.epoch = uuid.uuid4().hex
        self._lock = threading.Lock()
        self._leg = _MotorBuffer((51, 52))
        self._waist = _MotorBuffer((31, 32))
        self._head = _MotorBuffer((1, 2, 3))
        self._imu_pitch_down: float | None = None
        self._imu_stamp_ns: int = 0
        self._last_status: str = "unavailable"
        self._last_reason: str | None = "waiting for leg/waist/head joint states"
        self._last_torso_status: str = "unavailable"
        self._last_torso_reason: str | None = "waiting for head joint states"
        self._pub = None
        self._torso_pub = None
        self._subs = []
        self._attach(sub_node, pub_node)

    def _attach(self, sub_node, pub_node) -> None:
        if pub_node is not None:
            try:
                from std_msgs.msg import String
                from rclpy.qos import qos_profile_sensor_data
                self._pub = pub_node.create_publisher(String, self.topic, qos_profile_sensor_data)
                if self.torso_topic:
                    self._torso_pub = pub_node.create_publisher(
                        String, self.torso_topic, qos_profile_sensor_data
                    )
            except Exception as exc:
                self._last_reason = f"body mount publisher unavailable: {exc}"
        if sub_node is not None:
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
        a = msg.linear_acceleration
        norm = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        if not 8.0 <= norm <= 11.5:
            return  # Reject dynamic acceleration spikes.
        pitch = math.atan2(-a.z, -a.y)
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

    def torso_declaration(self, child_frame: str) -> dict | None:
        """Declare dynamic `motus.camera_mount/1` in `torso_link` for arm manipulation."""
        if not self.torso_topic:
            return None
        return {
            "schema": "motus.camera_mount/1",
            "topic": self.torso_topic,
            "parent_frame": self.torso_frame,
            "child_frame": child_frame,
            "mode": "dynamic",
            "length_unit": "m",
            "transform_direction": "body_from_camera",
            "source": "measured" if self._torso_accuracy_validated else "cad_head_fk_plus_calibrated_pitch",
            "version": "tianyi_torso_head_fk_v1",
            "epoch": self.epoch,
            "accuracy_validated": self._torso_accuracy_validated,
        }

    def status(self) -> dict:
        with self._lock:
            out = {
                "topic": self.topic,
                "mode": "dynamic",
                "parent_frame": self.body_frame,
                "status": self._last_status,
                "reason": self._last_reason,
                "accuracy_validated": False,
            }
            if self.torso_topic:
                out["torso_mount"] = {
                    "topic": self.torso_topic,
                    "mode": "dynamic",
                    "parent_frame": self.torso_frame,
                    "status": self._last_torso_status,
                    "reason": self._last_torso_reason,
                    "accuracy_validated": self._torso_accuracy_validated,
                }
            return out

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

        with self._lock:
            leg = self._leg.sample_at(stamp_ns)
            waist = self._waist.sample_at(stamp_ns)
            head = self._head.sample_at(stamp_ns)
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
                hip_pitch=leg[_HIP_PITCH_ID],
                knee_pitch=leg[_KNEE_PITCH_ID],
                waist_yaw=waist[_WAIST_YAW_ID],
                waist_pitch=waist[_WAIST_PITCH_ID],
                head_roll=head[_HEAD_ROLL_ID],
                head_pitch=head[_HEAD_PITCH_ID],
                head_yaw=head[_HEAD_YAW_ID],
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

    def compute_torso_packet(self, stamp_ns: int, child_frame: str) -> dict | None:
        """Build a `motus.camera_mount/1` packet in `torso_link` using only live head joints."""
        decl = self.torso_declaration(child_frame)
        if decl is None:
            return None
        packet = dict(decl)
        packet.pop("topic", None)
        packet.update(
            stamp_ns=stamp_ns,
            stamp_source="measurement",
            clock_id=self.clock_id,
        )
        if type(stamp_ns) is not int or stamp_ns <= 0 or not child_frame:
            packet.update(status="unavailable", reason="invalid capture stamp or child frame")
            with self._lock:
                self._last_torso_status, self._last_torso_reason = "unavailable", packet["reason"]
            return packet

        with self._lock:
            head = self._head.sample_at(stamp_ns)
            leg = self._leg.sample_at(stamp_ns)
            waist = self._waist.sample_at(stamp_ns)
            imu_pitch = self._imu_pitch_down
            imu_stamp = self._imu_stamp_ns
        if head is None:
            reason = "missing or stale joint status for head"
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_torso_status, self._last_torso_reason = "unavailable", reason
            return packet

        try:
            matrix = compute_torso_from_camera(
                head_roll=head[1],
                head_pitch=head[2],
                head_yaw=head[3],
                cam_xyz_in_head=self._torso_cam_xyz,
                pitch_offset_rad=self._torso_pitch_offset_rad,
            )
            # Cross-check against fresh camera IMU gravity vector when torso pitch
            # relative to gravity is known from leg/waist encoders (same guard as PR #780).
            imu_fresh = imu_pitch is not None and abs(stamp_ns - imu_stamp) <= 500_000_000
            if imu_fresh and leg is not None and waist is not None:
                # Rotate camera optical +Z (column 2 of T_torso_cam) into gravity-aligned world
                # frame via R_y(torso_pitch) so combined torso pitch + head yaw projects accurately
                # onto camera roll vs pitch instead of adding torso_pitch as a scalar.
                # Note: `torso_pitch = waist_pitch + hip_pitch` deliberately matches the calibrated
                # parallel-linkage leg model in `compute_body_from_camera` (line 104) where
                # `knee_pitch` does not enter torso tilt (verified on Tianyi 2.0 `10.100.129.72`:
                # 0.27 deg vs camera IMU).
                torso_pitch = waist[_WAIST_PITCH_ID] + leg[_HIP_PITCH_ID]
                z_world_z = (
                    -math.sin(torso_pitch) * matrix[0][2]
                    + math.cos(torso_pitch) * matrix[2][2]
                )
                expected_gravity_pitch = math.asin(max(-1.0, min(1.0, -z_world_z)))
                if abs(expected_gravity_pitch - imu_pitch) > _MAX_IMU_PITCH_DIFF_RAD:
                    reason = (
                        f"torso FK pitch ({math.degrees(expected_gravity_pitch):.1f} deg) disagrees with "
                        f"camera IMU ({math.degrees(imu_pitch):.1f} deg)"
                    )
                    packet.update(status="unavailable", reason=reason)
                    with self._lock:
                        self._last_torso_status, self._last_torso_reason = "unavailable", reason
                    return packet
                avail_reason = None
            elif imu_fresh:
                avail_reason = "imu cross-check skipped (missing leg/waist telemetry)"
            else:
                avail_reason = None
            packet.update(matrix=matrix, status="available", reason=avail_reason)
            with self._lock:
                self._last_torso_status, self._last_torso_reason = "available", avail_reason
        except Exception as exc:
            reason = str(exc)
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_torso_status, self._last_torso_reason = "unavailable", reason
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
        if self.torso_topic:
            torso_packet = self.compute_torso_packet(stamp_ns, child_frame)
            if torso_packet is not None and self._torso_pub is not None:
                try:
                    from std_msgs.msg import String
                    out = String()
                    out.data = json.dumps(torso_packet, allow_nan=False)
                    self._torso_pub.publish(out)
                except Exception as exc:
                    with self._lock:
                        self._last_torso_status = "unavailable"
                        self._last_torso_reason = f"torso mount publish failed: {exc}"
        return packet
