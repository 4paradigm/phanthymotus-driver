"""Dynamic ``motus.camera_mount/1`` from Q5 URDF kinematics and live ``/joint_states``.

ActuCore ``navi`` coordinates simultaneous head and chassis rotation only when
``camera_depth`` publishes a live ground-projected 4x4 transform
``base_link <- camera_color_optical_frame`` (``motus.camera_mount/1``) paired
nanosecond-for-nanosecond with each depth frame.

Following ``x-humanoid/tianyi2.0/head_body_mount.py`` and
``lejurobot/kuavo5-w/host/body_mount.py``, this module parses Q5's bundled
``resource/q5_model.urdf`` chain from ``base_link`` to ``head_rs_link``
(``ankle_joint`` -> ``knee_joint`` -> ``hip_joint`` -> ``waist_yaw_joint`` ->
``neck_yaw_joint`` -> ``neck_pitch_joint`` -> fixed ``head_rs_joint`` -> optical
basis), stamps incoming ``/joint_states`` on Orin ``host_realtime`` receipt so
NUC-to-Orin wall-clock skew cannot break depth pairing, interpolates at each
depth frame's capture timestamp, and builds ``motus.camera_mount/1`` packets.

Kept free of top-level ``rclpy`` imports so unit tests run on any host.
"""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path
import threading
import time
import uuid
import xml.etree.ElementTree as ET


SCHEMA = "motus.camera_mount/1"
DEFAULT_PARENT_FRAME = "base_link"
DEFAULT_CHILD_FRAME = "camera_color_optical_frame"
DEFAULT_ORIGIN = "ground_projected"
DEFAULT_SOURCE = "urdf_joint_fk"
DEFAULT_VERSION = "q5_urdf_fk_v1"
DEFAULT_CLOCK_ID = "host_realtime"
DEFAULT_JOINT_TOPIC = "/joint_states"
DEFAULT_TARGET_LINK = "head_rs_link"

# Q5's URDF places base_link on the drive-wheel axle (z=0), with head_rs_link
# at z=1.467 m in the standing posture (1.495 m in zero-leg posture). Flat-floor
# RealSense plane calibration on Beijing Q5 #010 (3,821 floor pixels across
# left/right carpet, 11-13 mm RMS) measured true camera height = 1.517 m
# (base_ground_z_m = 0.05 m) and true pitch-down = 27.7 deg vs 14.8 deg from
# the bundled wr1/lite URDF head_rs_joint (0.14655 rad = 8.4 deg) -> +0.225 rad
# (+12.9 deg) additional downward tilt on the physical RealSense mount. Without
# this offset, open floor projected to z = +0.33..+0.66 m above navi's 0.20 m
# floor cutoff. Keep accuracy_validated=False until multi-posture sweep is done.
DEFAULT_BASE_GROUND_Z_M = 0.05
DEFAULT_CAMERA_PITCH_OFFSET_RAD = 0.225

URDF_PATH = Path(__file__).resolve().parent / "resource" / "q5_model.urdf"

CHAIN_JOINTS: tuple[str, ...] = (
    "ankle_joint",
    "knee_joint",
    "hip_joint",
    "waist_yaw_joint",
    "neck_yaw_joint",
    "neck_pitch_joint",
)

# Timing tolerances matching Tianyi 2.0's dynamic camera mount contract.
_MAX_BRACKET_GAP_NS = 200_000_000   # 200 ms between bracketing /joint_states samples
_MAX_HOLD_AGE_NS = 150_000_000      # 150 ms bounded hold at stream head

# Optical frame (+x right, +y down, +z forward) -> ROS body frame (+x forward, +y left, +z up).
_OPTICAL_TO_BODY = (
    (0.0, 0.0, 1.0, 0.0),
    (-1.0, 0.0, 0.0, 0.0),
    (0.0, -1.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, 1.0),
)


def _is_finite(value) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _matmul4(a, b):
    return tuple(
        tuple(
            a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j]
            for j in range(4)
        )
        for i in range(4)
    )


def _axis_angle_tf(axis: tuple[float, float, float], angle: float):
    ax, ay, az = axis
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-12:
        raise ValueError("zero joint axis in URDF")
    x, y, z = ax / norm, ay / norm, az / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )


def _origin_tf(xyz: tuple[float, float, float], rpy: tuple[float, float, float]):
    rx, ry, rz = rpy
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    # Standard URDF fixed-axis XYZ (intrinsic ZYX): Rz(yaw) @ Ry(pitch) @ Rx(roll).
    return (
        (cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx, xyz[0]),
        (sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx, xyz[1]),
        (-sy, cy * sx, cy * cx, xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _parse_vec3(raw: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not raw:
        return default
    parts = [float(tok) for tok in raw.split()]
    if len(parts) != 3 or not all(math.isfinite(v) for v in parts):
        raise ValueError(f"invalid URDF 3-vector: {raw!r}")
    return (parts[0], parts[1], parts[2])


def load_urdf_chain(
    urdf_path: Path = URDF_PATH,
    *,
    root_link: str = DEFAULT_PARENT_FRAME,
    tip_link: str = DEFAULT_TARGET_LINK,
) -> tuple[tuple[str | None, tuple[tuple[float, ...], ...], tuple[float, float, float] | None], ...]:
    """Load the rigid+revolute kinematic chain ``root_link -> tip_link`` from URDF."""
    text = Path(urdf_path).read_text(encoding="utf-8")
    upper = text.upper()
    if "<!DOCTYPE" in upper or "<!ENTITY" in upper:
        raise ValueError("URDF must not contain DTD or entity declarations")
    root = ET.fromstring(text)
    if root.tag != "robot":
        raise ValueError("URDF root element must be <robot>")

    by_child: dict[str, ET.Element] = {}
    for joint in root.findall("joint"):
        child_el = joint.find("child")
        if child_el is None:
            continue
        child_link = child_el.get("link")
        if not child_link:
            continue
        if child_link in by_child:
            raise ValueError(f"ambiguous URDF parent for link {child_link!r}")
        by_child[child_link] = joint

    rev_joints: list[ET.Element] = []
    seen: set[str] = set()
    cur = tip_link
    while cur != root_link:
        if cur in seen:
            raise ValueError(f"cyclic URDF chain at {cur!r}")
        seen.add(cur)
        joint = by_child.get(cur)
        if joint is None:
            raise ValueError(f"no URDF path from {root_link!r} to {tip_link!r} (stopped at {cur!r})")
        rev_joints.append(joint)
        parent_el = joint.find("parent")
        if parent_el is None or not parent_el.get("link"):
            raise ValueError(f"URDF joint {joint.get('name')!r} missing parent link")
        cur = parent_el.get("link")

    chain = []
    for joint in reversed(rev_joints):
        jname = str(joint.get("name") or "")
        jtype = str(joint.get("type") or "")
        origin_el = joint.find("origin")
        xyz = _parse_vec3(origin_el.get("xyz") if origin_el is not None else None, (0.0, 0.0, 0.0))
        rpy = _parse_vec3(origin_el.get("rpy") if origin_el is not None else None, (0.0, 0.0, 0.0))
        origin_mat = _origin_tf(xyz, rpy)
        if jtype == "fixed":
            chain.append((None, origin_mat, None))
        elif jtype in ("revolute", "continuous"):
            axis_el = joint.find("axis")
            axis = _parse_vec3(axis_el.get("xyz") if axis_el is not None else None, (1.0, 0.0, 0.0))
            if math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2) < 1e-9:
                raise ValueError(f"zero joint axis for {jname!r}")
            chain.append((jname, origin_mat, axis))
        else:
            raise ValueError(f"unsupported URDF joint type {jtype!r} for {jname!r}")
    return tuple(chain)


_DEFAULT_CHAIN = None
_CHAIN_LOCK = threading.Lock()


def default_urdf_chain():
    """Lazily parse and cache the bundled Q5 URDF kinematic chain on first use."""
    global _DEFAULT_CHAIN
    if _DEFAULT_CHAIN is None:
        with _CHAIN_LOCK:
            if _DEFAULT_CHAIN is None:
                _DEFAULT_CHAIN = load_urdf_chain()
    return _DEFAULT_CHAIN


def compute_body_from_camera(
    joints: dict[str, float],
    *,
    base_ground_z_m: float = DEFAULT_BASE_GROUND_Z_M,
    camera_pitch_offset_rad: float = DEFAULT_CAMERA_PITCH_OFFSET_RAD,
    chain=None,
) -> list[list[float]]:
    """Compute ground-projected 4x4 ``base_link <- camera_color_optical_frame``."""
    if not _is_finite(base_ground_z_m) or not 0.0 <= float(base_ground_z_m) <= 0.5:
        raise ValueError("base_ground_z_m must be finite and in [0.0, 0.5]")
    if not _is_finite(camera_pitch_offset_rad) or not -math.pi / 2.0 <= float(camera_pitch_offset_rad) <= math.pi / 2.0:
        raise ValueError("camera_pitch_offset_rad must be finite and in [-pi/2, pi/2]")
    if not isinstance(joints, dict):
        raise ValueError("joints must be a mapping of joint_name -> radians")

    active_chain = default_urdf_chain() if chain is None else chain
    tf = _origin_tf((0.0, 0.0, float(base_ground_z_m)), (0.0, 0.0, 0.0))
    for jname, origin_mat, axis in active_chain:
        tf = _matmul4(tf, origin_mat)
        if jname is not None:
            raw_angle = joints.get(jname)
            if not _is_finite(raw_angle):
                raise ValueError(f"missing or non-finite joint angle for {jname!r}")
            tf = _matmul4(tf, _axis_angle_tf(axis, float(raw_angle)))
    if float(camera_pitch_offset_rad) != 0.0:
        # Apply calibrated bracket pitch offset in local head_rs_link (+Y = pitch down)
        # before the optical-basis swap so yaw turns never introduce phantom roll.
        tf = _matmul4(tf, _axis_angle_tf((0.0, 1.0, 0.0), float(camera_pitch_offset_rad)))
    tf = _matmul4(tf, _OPTICAL_TO_BODY)
    return [
        [tf[0][0], tf[0][1], tf[0][2], tf[0][3]],
        [tf[1][0], tf[1][1], tf[1][2], tf[1][3]],
        [tf[2][0], tf[2][1], tf[2][2], tf[2][3]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def extract_camera_yaw_pitch(matrix) -> tuple[float, float]:
    """Return ``(yaw_left_rad, pitch_down_rad)`` matching ``navi/policy.py``."""
    vx, vy, vz = float(matrix[0][2]), float(matrix[1][2]), float(matrix[2][2])
    horiz = math.hypot(vx, vy)
    return math.atan2(vy, vx), math.atan2(-vz, horiz)


def build_declaration(
    topic: str,
    *,
    epoch: str,
    child_frame: str = DEFAULT_CHILD_FRAME,
    parent_frame: str = DEFAULT_PARENT_FRAME,
    origin: str = DEFAULT_ORIGIN,
    source: str = DEFAULT_SOURCE,
    version: str = DEFAULT_VERSION,
    accuracy_validated: bool = False,
) -> dict:
    """Build the static ``vendor.body_mount`` block for ``motus.camera/1``."""
    decl = {
        "schema": SCHEMA,
        "topic": str(topic),
        "parent_frame": str(parent_frame),
        "child_frame": str(child_frame),
        "mode": "dynamic",
        "length_unit": "m",
        "transform_direction": "body_from_camera",
        "source": str(source),
        "version": str(version),
        "epoch": str(epoch),
        "accuracy_validated": bool(accuracy_validated),
    }
    if parent_frame in ("base_link", "body"):
        decl["origin"] = str(origin)
    return decl


class _JointBuffer:
    """Timestamped ring buffer for Q5 ``/joint_states`` samples."""

    def __init__(self, required_joints: tuple[str, ...] = CHAIN_JOINTS, maxlen: int = 256):
        self._required = tuple(required_joints)
        self._samples: deque[tuple[int, dict[str, float]]] = deque(maxlen=maxlen)

    def push(self, stamp_ns: int, positions: dict[str, float]) -> bool:
        if type(stamp_ns) is not int or stamp_ns <= 0:
            return False
        if not all(name in positions and _is_finite(positions[name]) for name in self._required):
            return False
        entry = {name: float(positions[name]) for name in self._required}
        if self._samples and stamp_ns <= self._samples[-1][0]:
            if stamp_ns == self._samples[-1][0]:
                self._samples[-1] = (stamp_ns, entry)
                return True
            return False
        self._samples.append((stamp_ns, entry))
        return True

    def sample_at(self, stamp_ns: int) -> dict[str, float] | None:
        if not self._samples or type(stamp_ns) is not int or stamp_ns <= 0:
            return None
        items = list(self._samples)
        for (ta, pa), (tb, pb) in zip(items, items[1:]):
            if ta <= stamp_ns <= tb:
                if tb - ta > _MAX_BRACKET_GAP_NS or tb == ta:
                    return None
                alpha = (stamp_ns - ta) / float(tb - ta)
                return {name: pa[name] + alpha * (pb[name] - pa[name]) for name in self._required}
        last_t, last_p = items[-1]
        if abs(stamp_ns - last_t) <= _MAX_HOLD_AGE_NS:
            return dict(last_p)
        return None


class Q5HeadBodyMount:
    """Dynamic ``motus.camera_mount/1`` source driven by Q5 ``/joint_states`` FK."""

    def __init__(
        self,
        sub_node=None,
        topic: str = "",
        *,
        epoch: str | None = None,
        body_frame: str = DEFAULT_PARENT_FRAME,
        child_frame: str = DEFAULT_CHILD_FRAME,
        clock_id: str = DEFAULT_CLOCK_ID,
        clock_fn=None,
        base_ground_z_m: float = DEFAULT_BASE_GROUND_Z_M,
        camera_pitch_offset_rad: float = DEFAULT_CAMERA_PITCH_OFFSET_RAD,
        joint_state_position_unit: str = "radians",
        joint_topic: str = DEFAULT_JOINT_TOPIC,
        urdf_path: Path | None = None,
    ):
        if joint_state_position_unit not in ("radians", "degrees"):
            raise ValueError("joint_state_position_unit must be 'radians' or 'degrees'")
        if not _is_finite(base_ground_z_m) or not 0.0 <= float(base_ground_z_m) <= 0.5:
            raise ValueError("base_ground_z_m must be finite and in [0.0, 0.5]")
        if not _is_finite(camera_pitch_offset_rad) or not -math.pi / 2.0 <= float(camera_pitch_offset_rad) <= math.pi / 2.0:
            raise ValueError("camera_pitch_offset_rad must be finite and in [-pi/2, pi/2]")

        self.topic = str(topic)
        self.body_frame = str(body_frame)
        self.child_frame = str(child_frame)
        self.clock_id = str(clock_id)
        self.epoch = str(epoch) if epoch else uuid.uuid4().hex
        self._clock_fn = clock_fn or time.time_ns
        self._base_ground_z_m = float(base_ground_z_m)
        self._camera_pitch_offset_rad = float(camera_pitch_offset_rad)
        self._position_unit = joint_state_position_unit
        self._joint_topic = str(joint_topic)
        self._chain = load_urdf_chain(urdf_path) if urdf_path is not None else default_urdf_chain()
        self._required_joints = tuple(jname for jname, _, _ in self._chain if jname is not None)

        self._lock = threading.Lock()
        self._buffer = _JointBuffer(self._required_joints)
        self._joint_samples = 0
        self._available_packets = 0
        self._unavailable_packets = 0
        self._last_status = "unavailable"
        self._last_reason: str | None = f"waiting for {self._joint_topic}"
        self._last_yaw_deg: float | None = None
        self._last_pitch_deg: float | None = None
        self._last_z_m: float | None = None
        self._last_stamp_ns: int | None = None
        self._sub = None
        self._attach(sub_node)

    def _attach(self, sub_node) -> None:
        if sub_node is None or not hasattr(sub_node, "create_subscription"):
            return
        try:
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState

            # BEST_EFFORT matches Q5's high-rate /joint_states broadcaster
            # (same compatibility rule as q5_sdk_client.py).
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._sub = sub_node.create_subscription(
                JointState, self._joint_topic, self._on_joint_states, qos
            )
        except Exception as exc:
            with self._lock:
                self._last_reason = f"{self._joint_topic} subscription unavailable: {exc}"

    def _on_joint_states(self, msg, *, stamp_ns: int | None = None) -> None:
        # Q5's internal NUC wall clock can differ from the Orin host clock by
        # several seconds (observed -6096 ms on Beijing Q5 #010). Stamp on Orin
        # host_realtime receipt so joint history shares the exact clock domain
        # as CameraDepthPlugin's depth frames.
        if stamp_ns is None:
            stamp_ns = int(self._clock_fn())
        names = getattr(msg, "name", None) or ()
        positions_raw = getattr(msg, "position", None) or ()
        needed = set(self._required_joints)
        positions: dict[str, float] = {}
        for idx, name in enumerate(names):
            if name not in needed or idx >= len(positions_raw):
                continue
            val = positions_raw[idx]
            if not _is_finite(val):
                continue
            val_f = float(val)
            if self._position_unit == "degrees":
                val_f = math.radians(val_f)
            positions[name] = val_f
        with self._lock:
            if self._buffer.push(stamp_ns, positions):
                self._joint_samples += 1

    def declaration(self, child_frame: str | None = None) -> dict:
        return build_declaration(
            self.topic,
            epoch=self.epoch,
            child_frame=child_frame or self.child_frame,
            parent_frame=self.body_frame,
        )

    def status(self) -> dict:
        with self._lock:
            return {
                "topic": self.topic,
                "mode": "dynamic",
                "parent_frame": self.body_frame,
                "child_frame": self.child_frame,
                "epoch": self.epoch,
                "status": self._last_status,
                "reason": self._last_reason,
                "accuracy_validated": False,
                "base_ground_z_m": self._base_ground_z_m,
                "camera_pitch_offset_rad": self._camera_pitch_offset_rad,
                "joint_samples": self._joint_samples,
                "available_packets": self._available_packets,
                "unavailable_packets": self._unavailable_packets,
                "last_cam_yaw_deg": self._last_yaw_deg,
                "last_cam_pitch_deg": self._last_pitch_deg,
                "last_cam_z_m": self._last_z_m,
                "last_stamp_ns": self._last_stamp_ns,
            }

    def compute_packet(self, stamp_ns: int, child_frame: str | None = None) -> dict:
        """Build one ``motus.camera_mount/1`` sample paired with ``stamp_ns``."""
        frame = str(child_frame or self.child_frame)
        packet = self.declaration(frame)
        packet.pop("topic", None)
        packet.update(
            stamp_ns=stamp_ns,
            stamp_source="measurement",
            clock_id=self.clock_id,
        )
        if type(stamp_ns) is not int or stamp_ns <= 0 or not frame:
            reason = "invalid capture stamp or child frame"
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_status, self._last_reason = "unavailable", reason
                self._unavailable_packets += 1
            return packet

        with self._lock:
            sampled = self._buffer.sample_at(stamp_ns)

        if sampled is None:
            reason = f"missing or stale {self._joint_topic} for {', '.join(self._required_joints)}"
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_status, self._last_reason = "unavailable", reason
                self._unavailable_packets += 1
            return packet

        try:
            matrix = compute_body_from_camera(
                sampled,
                base_ground_z_m=self._base_ground_z_m,
                camera_pitch_offset_rad=self._camera_pitch_offset_rad,
                chain=self._chain,
            )
            yaw_rad, pitch_rad = extract_camera_yaw_pitch(matrix)
            packet.update(matrix=matrix, status="available", reason=None)
            with self._lock:
                self._last_status, self._last_reason = "available", None
                self._available_packets += 1
                self._last_yaw_deg = round(math.degrees(yaw_rad), 2)
                self._last_pitch_deg = round(math.degrees(pitch_rad), 2)
                self._last_z_m = round(float(matrix[2][3]), 4)
                self._last_stamp_ns = stamp_ns
        except Exception as exc:
            reason = str(exc)
            packet.update(status="unavailable", reason=reason)
            with self._lock:
                self._last_status, self._last_reason = "unavailable", reason
                self._unavailable_packets += 1
        return packet
