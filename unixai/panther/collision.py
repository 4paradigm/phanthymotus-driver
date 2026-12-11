"""Panther self-collision and ground-collision detection.

Joint topology comes from ``resource/panther.urdf``. Runtime geometry comes
from the committed ``panther-mesh-box-model.urdf``, generated from the Panther
Pro's installed MH3 collision meshes. Missing or invalid mesh-derived boxes
are a hard error; inertial-fit primitives remain only for standalone legacy
geometry tests.

The runtime uses boxes from ``panther-mesh-box-model.urdf``. Inertial-fit
primitives remain available only when callers omit ``collision_urdf_text``
(for isolated geometry tests and offline diagnostics).

Usage:

    checker = PantherCollision(urdf_text)
    checker.check_state(joints, lifting_m)          # None or list of violations
    checker.check_path(joints, lifting_m, waypoints)  # raises on any violation
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

JointMap = Dict[str, float]
Waypoint = Dict[str, object]

CLEARANCE_DEFAULT = 0.01
# Physical floor in base_link frame, estimated from wheel geometry:
# wheel axis z=0.142, wheel center offset -0.025 within the wheel link,
# wheel radius ~0.063 => wheel bottom ~0.054 m above the floor.
FLOOR_Z_DEFAULT = 0.0
MESH_COLLISION_MODEL_PATH = Path(__file__).with_name("panther-mesh-box-model.urdf")


@dataclass
class Primitive:
    kind: str  # "sphere" | "capsule" | "box"
    radius: float = 0.0
    axis_x: float = 0.0
    axis_y: float = 0.0
    axis_z: float = 0.0
    length: float = 0.0
    hx: float = 0.0
    hy: float = 0.0
    hz: float = 0.0


@dataclass
class LinkNode:
    name: str
    parent: Optional[str]
    joint_type: str  # "revolute" | "prismatic" | "fixed"
    axis: Tuple[float, float, float]  # joint axis in the joint frame
    origin_xyz: Tuple[float, float, float]  # joint origin in parent frame
    prim: Primitive
    origin_rot: Tuple[Tuple[float, float, float], ...] = (
        (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
    )
    inertial_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rot: Tuple[Tuple[float, float, float], ...] = (
        (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
    )


def _parse_floats(s: str) -> List[float]:
    return [float(v) for v in s.split()]


def _principal_axes(tensor: List[List[float]], max_iter: int = 100) -> Tuple[float, ...]:
    """Eigenvalues of a symmetric 3x3 matrix (smallest, middle, largest)."""
    a = [row[:] for row in tensor]
    for _ in range(max_iter):
        off = 0.0
        for p in range(3):
            for q in range(p + 1, 3):
                if a[p][q] == 0.0:
                    continue
                theta_p, theta_q = a[p][p], a[q][q]
                t = a[p][q]
                phi = math.pi / 4 if abs(theta_q - theta_p) < 1e-12 else 0.5 * math.atan2(2 * t, theta_q - theta_p)
                c, s = math.cos(phi), math.sin(phi)
                for k in range(3):
                    if k == p or k == q:
                        continue
                    a[p][k] = c * a[p][k] + s * a[q][k]
                    a[q][k] = -s * a[p][k] + c * a[q][k]
                    a[k][p] = c * a[k][p] + s * a[k][q]
                    a[k][q] = -s * a[k][p] + c * a[k][q]
                a[p][p] = c * c * theta_p + 2 * c * s * t + s * s * theta_q
                a[q][q] = s * s * theta_p - 2 * c * s * t + c * c * theta_q
                a[p][q] = a[q][p] = 0.0
                off += t * t
        if off < 1e-12:
            break
    return tuple(sorted(round(a[i][i], 8) for i in range(3)))


def _inertia_tensor(mass: float, inertial: ET.Element) -> List[List[float]]:
    i = inertial.find("inertia")
    return [
        [float(i.get("ixx")), float(i.get("ixy")), float(i.get("ixz"))],
        [float(i.get("ixy")), float(i.get("iyy")), float(i.get("iyz"))],
        [float(i.get("ixz")), float(i.get("iyz")), float(i.get("izz"))],
    ]


def _fit_primitive(mass: float, eigvals: Tuple[float, ...], is_arm: bool, is_body: bool) -> Primitive:
    eig = sorted(eigvals)
    if is_arm or (eig[2] > 0.0 and eig[0] > 0.0 and eig[2] / eig[0] > 2.0):
        # Elongated body: capsule along the largest-moment axis.
        length = math.sqrt(max(12.0 * eig[2] / mass, 1e-8))
        radius = math.sqrt(max(2.0 * eig[0] / mass, 1e-8))
        return Primitive("capsule", radius=radius, length=min(length, 2.0),
                         axis_x=0.0, axis_y=0.0, axis_z=1.0)
    if is_body or (eig[0] > 0.0 and eig[2] / eig[0] < 1.5 and eig[0] < 0.1):
        # Compact flat body: box fitted from the inertial ellipsoid.
        hx = math.sqrt(max((12.0 / mass) * (eigvals[1] + eigvals[2] - eigvals[0]), 1e-8) / 2.0)
        hy = math.sqrt(max((12.0 / mass) * (eigvals[0] + eigvals[2] - eigvals[1]), 1e-8) / 2.0)
        hz = math.sqrt(max((12.0 / mass) * (eigvals[0] + eigvals[1] - eigvals[2]), 1e-8) / 2.0)
        return Primitive("box", hx=hx, hy=hy, hz=hz)
    # Compact body: sphere sized from the smallest moment.
    radius = math.sqrt(max(2.5 * eig[0] / mass, 1e-8))
    return Primitive("sphere", radius=max(radius, 1e-4))


def _unit(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    n = math.sqrt(sum(x * x for x in v))
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    return tuple(x / n for x in v)


def _scale(v: Tuple[float, float, float], s: float) -> Tuple[float, float, float]:
    return tuple(x * s for x in v)


def _rot_about(axis: Tuple[float, float, float], q: float) -> Tuple[Tuple[float, float, float], ...]:
    """Rotation matrix about a unit axis (Rodrigues' formula)."""
    x, y, z = axis
    c, s = math.cos(q), math.sin(q)
    v = 1.0 - c
    return (
        (c + x * x * v, x * y * v - z * s, x * z * v + y * s),
        (y * x * v + z * s, c + y * y * v, y * z * v - x * s),
        (z * x * v - y * s, z * y * v + x * s, c + z * z * v),
    )


def _matmul(a: Tuple[Tuple[float, float, float], ...],
            b: Tuple[Tuple[float, float, float], ...]) -> Tuple[Tuple[float, float, float], ...]:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _matvec(m: Tuple[Tuple[float, float, float], ...], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def _matvecT(m: Tuple[Tuple[float, float, float], ...], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return tuple(sum(m[k][i] * v[k] for k in range(3)) for i in range(3))


def _rpy_rotation(rpy: Tuple[float, float, float]) -> Tuple[Tuple[float, float, float], ...]:
    """URDF fixed-axis roll, pitch, yaw rotation (Rz(yaw) * Ry(pitch) * Rx(roll))."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _box_corners(hx: float, hy: float, hz: float, rot: Tuple[Tuple[float, float, float], ...]) -> List[Tuple[float, float, float]]:
    corners = []
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            for sz in (-hz, hz):
                corners.append((rot[0][0]*sx + rot[0][1]*sy + rot[0][2]*sz,
                                rot[1][0]*sx + rot[1][1]*sy + rot[1][2]*sz,
                                rot[2][0]*sx + rot[2][1]*sy + rot[2][2]*sz))
    return corners


def _capsule_segments(prim: Primitive) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    half = prim.length * 0.5
    return ((-half * prim.axis_x, -half * prim.axis_y, -half * prim.axis_z),
            (half * prim.axis_x, half * prim.axis_y, half * prim.axis_z))


def _transformed_endpoints(center: Tuple[float, float, float],
                           rot: Tuple[Tuple[float, float, float], ...],
                           prim: Primitive) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Global capsule segment endpoints (segment transformed by the link pose)."""
    seg1, seg2 = _capsule_segments(prim)
    r1, r2 = _matvec(rot, seg1), _matvec(rot, seg2)
    return (tuple(center[i] + r1[i] for i in range(3)),
            tuple(center[i] + r2[i] for i in range(3)))


def _segment_segment(a1: Tuple[float, float, float], a2: Tuple[float, float, float],
                     b1: Tuple[float, float, float], b2: Tuple[float, float, float]) -> float:
    d = tuple(a2[i] - a1[i] for i in range(3))
    e = tuple(b2[i] - b1[i] for i in range(3))
    f = tuple(a1[i] - b1[i] for i in range(3))
    dd = sum(x * x for x in d)
    ee = sum(x * x for x in e)
    de = sum(x * y for x, y in zip(d, e))
    ef = sum(x * y for x, y in zip(e, f))
    fd = sum(x * y for x, y in zip(d, f))
    denom = dd * ee - de * de
    if denom < 1e-12 or dd < 1e-12:
        if dd < 1e-12:
            return math.sqrt(sum((b1[i] - a1[i]) ** 2 for i in range(3)))
        t = max(0.0, min(1.0, -fd / dd))
        closest_a = tuple(a1[i] + t * d[i] for i in range(3))
        return math.sqrt(sum((closest_a[i] - b1[i]) ** 2 for i in range(3)))
    t = max(0.0, min(1.0, (ef * de - fd * ee) / denom))
    u = max(0.0, min(1.0, (de * t + ef) / ee))
    pa = tuple(a1[i] + t * d[i] for i in range(3))
    pb = tuple(b1[i] + u * e[i] for i in range(3))
    return math.sqrt(sum((pa[i] - pb[i]) ** 2 for i in range(3)))


def _sphere_capsule(sc: Tuple[float, float, float], sr: float,
                    c1: Tuple[float, float, float], c2: Tuple[float, float, float], cr: float) -> float:
    d = tuple(c2[i] - c1[i] for i in range(3))
    dd = sum(x * x for x in d)
    if dd < 1e-12:
        return math.sqrt(sum((sc[i] - c1[i]) ** 2 for i in range(3))) - sr - cr
    t = max(0.0, min(1.0, sum((sc[i] - c1[i]) * d[i] for i in range(3)) / dd))
    closest = tuple(c1[i] + t * d[i] for i in range(3))
    return math.sqrt(sum((sc[i] - closest[i]) ** 2 for i in range(3))) - sr - cr


def _sphere_sphere(c1: Tuple[float, float, float], r1: float,
                   c2: Tuple[float, float, float], r2: float) -> float:
    d = math.sqrt(sum((c1[i] - c2[i]) ** 2 for i in range(3)))
    return d - r1 - r2


def _point_box(p: Tuple[float, float, float],
               center: Tuple[float, float, float], hx: float, hy: float, hz: float,
               rot: Tuple[Tuple[float, float, float], ...]) -> float:
    """Signed distance from point p to box (center, half-extents, orientation)."""
    q = _matvecT(rot, tuple(p[i] - center[i] for i in range(3)))
    clamped = tuple(max(-e, min(e, v)) for v, e in zip(q, (hx, hy, hz)))
    return math.sqrt(sum((q[i] - clamped[i]) ** 2 for i in range(3)))


def _sphere_box(sc: Tuple[float, float, float], sr: float,
                prim_b: Primitive, center_b: Tuple[float, float, float],
                rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    return _point_box(sc, center_b, prim_b.hx, prim_b.hy, prim_b.hz, rot_b) - sr


def _capsule_box(prim_c: Primitive, c1: Tuple[float, float, float], c2: Tuple[float, float, float],
                 cr: float, prim_b: Primitive, center_b: Tuple[float, float, float],
                 rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    d1 = _point_box(c1, center_b, prim_b.hx, prim_b.hy, prim_b.hz, rot_b)
    d2 = _point_box(c2, center_b, prim_b.hx, prim_b.hy, prim_b.hz, rot_b)
    return min(d1, d2) - cr


def _box_projections(prim_a, center_a, rot_a, prim_b, center_b, rot_b):
    axes: List[Tuple[float, float, float]] = []
    for i in range(3):
        axes.append((rot_a[0][i], rot_a[1][i], rot_a[2][i]))
        axes.append((rot_b[0][i], rot_b[1][i], rot_b[2][i]))
    axes.extend(_cross(a, b) for a in zip(*rot_a) for b in zip(*rot_b))

    half_a = (prim_a.hx, prim_a.hy, prim_a.hz)
    half_b = (prim_b.hx, prim_b.hy, prim_b.hz)
    delta = tuple(b-a for a, b in zip(center_a, center_b))
    for ax in axes:
        length = math.sqrt(sum(value * value for value in ax))
        if length < 1e-9:
            # Cross products of parallel box axes are zero and do not define
            # a separating direction.
            continue
        ax = _scale(ax, 1 / length)
        radius_a = sum(h * abs(p) for h, p in zip(half_a, _matvecT(rot_a, ax)))
        radius_b = sum(h * abs(p) for h, p in zip(half_b, _matvecT(rot_b, ax)))
        distance = sum(d * v for d, v in zip(delta, ax))
        yield ax, distance, radius_a + radius_b


def _box_box(prim_a, center_a, rot_a, prim_b, center_b, rot_b):
    return max(abs(distance) - radius for _, distance, radius in
               _box_projections(prim_a, center_a, rot_a, prim_b, center_b, rot_b))


def _swept_box_violation(a, b, delta_z, clearance):
    """Intersect the axis intervals where the projected gap is below clearance."""
    lower, upper = 0., 1.
    for axis, distance, radius in _box_projections(*a, *b):
        limit = radius + clearance
        slope = axis[2] * delta_z
        if slope == 0:
            if abs(distance) >= limit:
                return None
            continue
        entry, exit = sorted(((-limit - distance) / slope, (limit - distance) / slope))
        lower, upper = max(lower, entry), min(upper, exit)
        if lower >= upper:
            return None
    return (lower + upper) / 2


def _pair_distance(prim_a: Primitive, center_a: Tuple[float, float, float], rot_a: Tuple[Tuple[float, float, float], ...],
                   prim_b: Primitive, center_b: Tuple[float, float, float], rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    if prim_a.kind == "sphere" and prim_b.kind == "sphere":
        return _sphere_sphere(center_a, prim_a.radius, center_b, prim_b.radius)
    if prim_a.kind == "sphere" and prim_b.kind == "capsule":
        se1, se2 = _transformed_endpoints(center_b, rot_b, prim_b)
        return _sphere_capsule(center_a, prim_a.radius, se1, se2, prim_b.radius)
    if prim_a.kind == "capsule" and prim_b.kind == "sphere":
        se1, se2 = _transformed_endpoints(center_a, rot_a, prim_a)
        return _sphere_capsule(center_b, prim_b.radius, se1, se2, prim_a.radius)
    if prim_a.kind == "sphere" and prim_b.kind == "box":
        return _sphere_box(center_a, prim_a.radius, prim_b, center_b, rot_b)
    if prim_a.kind == "box" and prim_b.kind == "sphere":
        return _sphere_box(center_b, prim_b.radius, prim_a, center_a, rot_a)
    if prim_a.kind == "capsule" and prim_b.kind == "box":
        return _capsule_box(prim_a, *_transformed_endpoints(center_a, rot_a, prim_a),
                            prim_a.radius, prim_b, center_b, rot_b)
    if prim_a.kind == "box" and prim_b.kind == "capsule":
        return _capsule_box(prim_b, *_transformed_endpoints(center_b, rot_b, prim_b),
                            prim_b.radius, prim_a, center_a, rot_a)
    if prim_a.kind == "box" and prim_b.kind == "box":
        return _box_box(prim_a, center_a, rot_a, prim_b, center_b, rot_b)
    # capsule-capsule fallback: segment-segment with radius sum.
    a1, a2 = _transformed_endpoints(center_a, rot_a, prim_a)
    b1, b2 = _transformed_endpoints(center_b, rot_b, prim_b)
    d = _segment_segment(a1, a2, b1, b2)
    return d - prim_a.radius - prim_b.radius


class PantherCollision:
    """Kinematic collision checker for the Panther platform."""

    ARM_JOINT_NAMES = (
        "joint_la0", "joint_la1", "joint_la2", "joint_la3",
        "joint_la4", "joint_la5", "joint_la6", "joint_la7",
        "joint_ra0", "joint_ra1", "joint_ra2", "joint_ra3",
        "joint_ra4", "joint_ra5", "joint_ra6", "joint_ra7",
    )
    BODY_JOINT_NAME = "body_joint"
    HEAD_JOINT_NAMES = ("joint_head0", "joint_head1")

    def __init__(self, urdf_text: str, clearance_m: float = CLEARANCE_DEFAULT,
                 floor_z_m: float = FLOOR_Z_DEFAULT, floor_tolerance_m: float = 0.02,
                 collision_urdf_text: Optional[str] = None):
        self.clearance = float(clearance_m)
        self.floor_z = float(floor_z_m)
        self.floor_tolerance = float(floor_tolerance_m)
        if not all(math.isfinite(v) for v in (self.clearance, self.floor_z, self.floor_tolerance)):
            raise ValueError("collision settings must be finite")
        if self.clearance < 0 or self.floor_tolerance < 0:
            raise ValueError("collision clearance and floor tolerance must be non-negative")
        self.root = ET.fromstring(urdf_text)
        self.mesh_boxes: Dict[str, List[Tuple[Primitive, Tuple[float, float, float],
                                                Tuple[Tuple[float, float, float], ...]]]] = {}
        if collision_urdf_text is not None:
            self._load_mesh_boxes(collision_urdf_text)
        self.nodes: Dict[str, LinkNode] = {}
        self.joint_for_child: Dict[str, str] = {}
        self._build_model()
        self.moveable_pairs: List[Tuple[str, str]] = []
        self.ground_links: List[Tuple[str, str]] = []
        self._select_pairs()
        self.lift_links = set()
        for name, node in self.nodes.items():
            if self.joint_for_child.get(name) == self.BODY_JOINT_NAME:
                if (node.joint_type != "prismatic" or
                        _matvec(node.origin_rot, node.axis) != (0., 0., 1.) or node.parent != "base_link"):
                    raise ValueError("expected vertical lift joint attached to base_link")
                self.lift_links.add(name)
            elif node.parent in self.lift_links:
                self.lift_links.add(name)

    def _load_mesh_boxes(self, collision_urdf_text: str) -> None:
        """Load box envelopes and verify their kinematic frames match source URDF."""
        collision_root = ET.fromstring(collision_urdf_text)
        source_joints = {j.get("name"): j for j in self.root.findall("joint")}
        model_joints = {j.get("name"): j for j in collision_root.findall("joint")}
        if source_joints.keys() != model_joints.keys():
            raise ValueError("mesh collision model joint names do not match Panther URDF")
        for name, source in source_joints.items():
            model = model_joints[name]
            for tag in ("parent", "child"):
                if source.find(tag).get("link") != model.find(tag).get("link"):
                    raise ValueError(f"mesh collision model topology mismatch at {name}")
            for tag in ("origin", "axis"):
                a, b = source.find(tag), model.find(tag)
                if (a is None) != (b is None):
                    raise ValueError(f"mesh collision model {tag} mismatch at {name}")
                if a is not None:
                    for field in (("xyz", "rpy") if tag == "origin" else ("xyz",)):
                        if _parse_floats(a.get(field, "0 0 0")) != _parse_floats(b.get(field, "0 0 0")):
                            raise ValueError(f"mesh collision model {tag}.{field} mismatch at {name}")
        for link in collision_root.findall("link"):
            name = link.get("name")
            for collision in link.findall("collision"):
                box = collision.find("geometry/box")
                if box is None:
                    raise ValueError(f"mesh collision geometry for {name} is not a box")
                size = _parse_floats(box.get("size", ""))
                if len(size) != 3 or not all(math.isfinite(v) and v > 0 for v in size):
                    raise ValueError(f"invalid mesh collision box size for {name}")
                origin = collision.find("origin")
                xyz = tuple(_parse_floats(origin.get("xyz", "0 0 0"))) if origin is not None else (0., 0., 0.)
                rpy = tuple(_parse_floats(origin.get("rpy", "0 0 0"))) if origin is not None else (0., 0., 0.)
                if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in (*xyz, *rpy)):
                    raise ValueError(f"invalid mesh collision box origin for {name}")
                self.mesh_boxes.setdefault(name, []).append((
                    Primitive("box", hx=size[0]/2, hy=size[1]/2, hz=size[2]/2),
                    xyz, _rpy_rotation(rpy)))
        if not self.mesh_boxes or "base_link" not in self.mesh_boxes:
            raise ValueError("mesh collision model has no base geometry")
        missing_arms = {f"link_{side}a{i}" for side in ("l", "r") for i in range(8)} - self.mesh_boxes.keys()
        if missing_arms:
            raise ValueError("mesh collision model missing arm geometry: " + ", ".join(sorted(missing_arms)))

    def _build_model(self) -> None:
        root = self.root
        joint_elems: Dict[str, ET.Element] = {}
        joint_params: Dict[str, Dict[str, Any]] = {}
        for j in root.iter("joint"):
            jname = j.get("name")
            if not jname:
                continue
            jtype = j.get("type")
            params: Dict[str, Any] = {"type": jtype or "revolute"}
            limit = j.find("limit")
            if limit is not None:
                params["min"] = float(limit.get("lower", 0.0))
                params["max"] = float(limit.get("upper", 0.0))
                params["effort"] = float(limit.get("effort", 0.0))
                params["velocity"] = float(limit.get("velocity", 0.0))
            joint_params[jname] = params
            joint_elems[jname] = j
        links = {link.get("name"): link for link in root.iter("link") if link.get("name")}

        children: Dict[str, List[str]] = {}
        parent_for_child: Dict[str, str] = {}
        joint_for_child: Dict[str, str] = {}
        self.joint_for_child = joint_for_child
        for jname, j in joint_elems.items():
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            children.setdefault(parent, []).append(child)
            parent_for_child[child] = parent
            joint_for_child[child] = jname

        order: List[str] = []
        queue: List[str] = ["base_link"]
        while queue:
            name = queue.pop(0)
            order.append(name)
            for child in children.get(name, []):
                queue.append(child)

        # Collect inertial data and repair known corrupted right-arm links.
        link_inertias = {}
        for name in order:
            link = links.get(name)
            if link is None:
                continue
            inert = link.find("inertial")
            mass, eig = 1e-6, (1e-14, 1e-14, 1e-14)
            inertial_offset = (0.0, 0.0, 0.0)
            if inert is not None:
                try:
                    mass = float(inert.find("mass").get("value"))
                    inertial_offset = tuple(_parse_floats(inert.find("origin").get("xyz", "0 0 0")))
                    eig = _principal_axes(_inertia_tensor(mass, inert))
                except (AttributeError, ValueError):
                    pass
            link_inertias[name] = (mass, inertial_offset, eig)

        for name in link_inertias:
            if not (name.startswith("link_ra") and name[7:].isdigit()) or name == "link_ra0":
                continue
            digit = name[7:]
            left = f"link_la{digit}"
            mass, inertial_offset, eig = link_inertias[name]
            if mass > 1.0 or eig[2] > 1.0:
                lm, lo, le = link_inertias[left]
                link_inertias[name] = (lm, inertial_offset, le)

        for name in order:
            mass, inertial_offset, eig = link_inertias[name]
            is_arm = name.startswith("link_la") or name.startswith("link_ra")
            is_body = name in ("body_link", "base_link")
            jtype = "base"
            jaxis = (1, 0, 0)  # URDF default when no axis is declared
            jorigin = (0.0, 0.0, 0.0)
            jorigin_rot = _rpy_rotation((0.0, 0.0, 0.0))
            jname_for_node = joint_for_child.get(name)
            if jname_for_node is not None:
                jp = joint_params[jname_for_node]
                jtype = jp["type"]
                joint = joint_elems[jname_for_node]
                axis_elem = joint.find("axis")
                if axis_elem is not None and jtype in ("revolute", "continuous", "prismatic"):
                    parsed_axis = tuple(_parse_floats(axis_elem.get("xyz", "1 0 0")))
                    if len(parsed_axis) != 3 or not all(math.isfinite(v) for v in parsed_axis):
                        raise ValueError(f"invalid axis for {jname_for_node}")
                    jaxis = _unit(parsed_axis)
                    if not any(jaxis):
                        raise ValueError(f"zero axis for {jname_for_node}")
                origin_elem = joint.find("origin")
                if origin_elem is not None:
                    jorigin = tuple(_parse_floats(origin_elem.get("xyz", "0 0 0")))
                    rpy = tuple(_parse_floats(origin_elem.get("rpy", "0 0 0")))
                    jorigin_rot = _rpy_rotation(rpy)
            self.nodes[name] = LinkNode(
                name=name, parent=None if name == "base_link" else parent_for_child.get(name),
                joint_type=jtype, axis=jaxis,
                origin_xyz=jorigin,
                prim=_fit_primitive(mass, eig, is_arm, is_body), origin_rot=jorigin_rot,
                inertial_offset=inertial_offset,
            )

    def _select_pairs(self) -> None:
        names = list(self.nodes.keys())
        arm_names = [n for n in names if n.startswith("link_la") or n.startswith("link_ra")]
        body_names = [n for n in names if n.startswith("link_head") or n == "body_link"]
        wheel_names = [n for n in names if "rev" in n]

        la = [n for n in arm_names if n.startswith("link_la")]
        ra = [n for n in arm_names if n.startswith("link_ra")]
        for a in la:
            for b in ra:
                self.moveable_pairs.append((a, b))

        for a in arm_names:
            for b in body_names:
                if not b.startswith("link_head"):
                    self.moveable_pairs.append((a, b))

        grippers = [n for n in names if n.startswith("link_lf") or n.startswith("link_rf")]
        if self.mesh_boxes:
            grippers.extend(n for n in ("left_connector", "right_connector") if n in self.mesh_boxes)
            for n in arm_names + grippers:
                self.moveable_pairs.append((n, "base_link"))
            for a in grippers:
                if a.startswith("link_lf") or a == "left_connector":
                    self.moveable_pairs.extend((a, b) for b in grippers
                                               if b.startswith("link_rf") or b == "right_connector")
        for g in grippers:
            for a in arm_names:
                if g != a:
                    self.moveable_pairs.append((g, a))
            for b in body_names:
                if not b.startswith("link_head"):
                    self.moveable_pairs.append((g, b))

        self.ground_links = [(n, "wheel") for n in wheel_names] + [("base_link", "base")]

    # ------------------------------------------------------------------
    # Forward kinematics
    # ------------------------------------------------------------------
    def pose(self, joints: JointMap, lifting_m: float) -> Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
        """Return {link: (frame origin, rotation)} in base_link coordinates."""
        q: Dict[str, float] = {}
        for name in self.ARM_JOINT_NAMES:
            if name in joints:
                q[name] = float(joints[name])
        q[self.BODY_JOINT_NAME] = float(lifting_m)
        for name in self.HEAD_JOINT_NAMES:
            if name in joints:
                q[name] = float(joints[name])

        out: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {}
        for name in self.nodes:
            node = self.nodes[name]
            if node.parent is None:
                node.origin = (0.0, 0.0, 0.0)
                node.rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
                out[name] = (node.origin, node.rot)
                continue
            po, pr = out[node.parent]
            joint_name = self.joint_for_child.get(name)
            qval = q.get(joint_name, 0.0) if joint_name is not None else 0.0
            parent_offset = _matvec(pr, node.origin_xyz)
            if node.joint_type in ("revolute", "continuous"):
                rot = _matmul(_matmul(pr, node.origin_rot), _rot_about(node.axis, qval))
            elif node.joint_type == "prismatic":
                rot = _matmul(pr, node.origin_rot)
                axis_offset = _matvec(node.origin_rot, _scale(node.axis, qval))
                parent_offset = _matvec(pr, tuple(node.origin_xyz[i] + axis_offset[i] for i in range(3)))
            else:  # fixed joint
                rot = _matmul(pr, node.origin_rot)
            node.rot = rot
            node.origin = tuple(po[i] + parent_offset[i] for i in range(3))
            out[name] = (node.origin, node.rot)
        return out

    def center(self, pose: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]],
               name: str) -> Tuple[float, float, float]:
        """Primitive center in base_link coordinates (inertial origin, not frame origin)."""
        origin, rot = pose[name]
        off = self.nodes[name].inertial_offset
        return tuple(origin[i] + sum(rot[i][k] * off[k] for k in range(3)) for i in range(3))

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def check_state(self, joints: JointMap, lifting_m: float) -> Optional[List[Dict]]:
        """Return None if clear; otherwise list of violation dicts."""
        pose = self.pose(joints, lifting_m)
        world_boxes = {name: self._world_mesh_boxes(pose, name) for name in self.mesh_boxes}
        violations: List[Dict] = []
        for a, b in self.moveable_pairs:
            if a not in pose or b not in pose:
                continue
            if self.mesh_boxes:
                arm, gripper = (a, b) if a.startswith("link_l") and b.startswith("link_lf") else (
                    (b, a) if b.startswith("link_l") and a.startswith("link_lf") else (None, None))
                if arm and gripper:
                    # The palm/fingers are a fitted tool assembly on the same
                    # arm; their close reach envelopes are not self-collision pairs.
                    continue
                arm, gripper = (a, b) if a.startswith("link_r") and b.startswith("link_rf") else (
                    (b, a) if b.startswith("link_r") and a.startswith("link_rf") else (None, None))
                if arm and gripper:
                    continue
                if "body_link" in (a, b):
                    arm_link = b if a == "body_link" else a
                    if arm_link.startswith(("link_la", "link_ra")) and int(arm_link[7:]) <= 5:
                        # Shoulder/upper-arm meshes are designed to pass
                        # alongside and partly within the chest envelope.
                        continue
                if self._kinematic_distance(a, b) <= 2:
                    # Adjacent housings overlap by design; pairwise box bounds
                    # are particularly conservative around shared joints.
                    continue
                a_boxes, b_boxes = world_boxes.get(a, ()), world_boxes.get(b, ())
                if not a_boxes or not b_boxes:
                    continue
                best = min(_pair_distance(pa, ca, ra, pb, cb, rb)
                           for pa, ca, ra in a_boxes for pb, cb, rb in b_boxes)
                if best < self.clearance:
                    violations.append({"pair": (a, b), "type": "box/box",
                                       "distance_m": round(best, 4)})
                continue
            ca = self.center(pose, a)
            cb = self.center(pose, b)
            dist = _pair_distance(self.nodes[a].prim, ca, pose[a][1],
                                  self.nodes[b].prim, cb, pose[b][1])
            if dist < self.clearance:
                violations.append({
                    "pair": (a, b),
                    "type": f"{self.nodes[a].prim.kind}/{self.nodes[b].prim.kind}",
                    "distance_m": round(dist, 4),
                })
        ground_links = self.ground_links
        if self.mesh_boxes:
            # The base STL contains the entire fixed assembly, including the
            # rear column. Check floor contact for wheels and all lift descendants.
            ground_links = [(name, "wheel") for name, _ in self.ground_links if name != "base_link"]
            ground_links += [(name, "lift") for name in world_boxes if name in self.lift_links]
        for name, kind in ground_links:
            if name not in pose:
                continue
            if self.mesh_boxes:
                bottoms = []
                for prim, center, rot in world_boxes.get(name, ()):
                    q = _matvecT(rot, (0, 0, 1))
                    bottoms.append(center[2] - (prim.hx*abs(q[0]) + prim.hy*abs(q[1]) + prim.hz*abs(q[2])))
                if not bottoms:
                    continue
                bottom = min(bottoms)
                threshold = self.floor_z + (self.clearance if kind == "lift" else -self.floor_tolerance)
                if bottom < threshold:
                    violations.append({"pair": (f"{name}::ground", "floor"),
                                       "type": "box/floor",
                                       "distance_m": round(bottom-self.floor_z, 4)})
                continue
            center = self.center(pose, name)
            prim = self.nodes[name].prim
            if prim.kind == "sphere":
                bottom = center[2] - prim.radius
            elif prim.kind == "capsule":
                half = prim.length * 0.5
                rot = pose[name][1]
                az = rot[2][0] * prim.axis_x + rot[2][1] * prim.axis_y + rot[2][2] * prim.axis_z
                bottom = center[2] - abs(az) * half - prim.radius
            else:  # box
                rot = pose[name][1]
                q = _matvecT(rot, (0, 0, 1))
                bottom = center[2] - (prim.hx * abs(q[0]) + prim.hy * abs(q[1]) + prim.hz * abs(q[2]))
            if bottom < self.floor_z - self.floor_tolerance:
                violations.append({
                    "pair": (f"{name}::ground", "floor"),
                    "type": f"{prim.kind}/floor",
                    "distance_m": round(bottom - self.floor_z, 4),
                })
        return violations if violations else None

    def _world_mesh_boxes(self, pose, link_name):
        """Return (primitive, center, rotation) for the link's mesh-derived boxes."""
        link_origin, link_rotation = pose[link_name]
        result = []
        for primitive, offset, local_rotation in self.mesh_boxes.get(link_name, ()):
            rotated_offset = _matvec(link_rotation, offset)
            center = tuple(link_origin[i] + rotated_offset[i] for i in range(3))
            result.append((primitive, center, _matmul(link_rotation, local_rotation)))
        return result

    def _kinematic_distance(self, first, second):
        def ancestors(name):
            result = {name: 0}
            distance = 0
            while self.nodes[name].parent is not None:
                name = self.nodes[name].parent
                distance += 1
                result[name] = distance
            return result
        a, b = ancestors(first), ancestors(second)
        return min((da+b[link] for link, da in a.items() if link in b), default=10**6)

    def check_lifting_motion(self, joints: JointMap, current_m: float, target_m: float) -> None:
        """Check endpoints and the continuous vertical sweep of moving boxes."""
        if not all(math.isfinite(height) for height in (current_m, target_m)):
            raise ValueError("lifting heights must be finite")
        for label, height in (("initial", current_m), ("target", target_m)):
            violations = self.check_state(joints, height)
            if violations:
                raise ValueError(f"lifting {label} state: {self._violation_error(violations)}")
        if target_m == current_m or not self.mesh_boxes:
            return
        pose = self.pose(joints, current_m)
        world_boxes = {name: self._world_mesh_boxes(pose, name) for name in self.mesh_boxes}
        for a, b in self.moveable_pairs:
            a_moves, b_moves = a in self.lift_links, b in self.lift_links
            if a_moves == b_moves or self._kinematic_distance(a, b) <= 2:
                continue
            # The current pair table only has base_link pairs across the lift
            # joint. The arm/chest and same-arm exclusions are lift-invariant.
            delta_z = (target_m - current_m) * (1 if b_moves else -1)
            for box_a in world_boxes.get(a, ()):
                for box_b in world_boxes.get(b, ()):
                    fraction = _swept_box_violation(box_a, box_b, delta_z, self.clearance)
                    if fraction is not None:
                        height = current_m + fraction * (target_m - current_m)
                        raise ValueError(f"lifting sweep clearance violated: {a} / {b} at {height:.4f} m")

    def check_path(self, joints: JointMap, lifting_m: float,
                   waypoints: List[Waypoint], sample_rad_deg: float = 1.0,
                   sample_lift_m: float = 0.005) -> None:
        """Check the initial state and each segment to a (possibly partial) target."""
        if not waypoints:
            raise ValueError("check_path requires at least one waypoint")
        if not all(math.isfinite(step) and step > 0 for step in (sample_rad_deg, sample_lift_m)):
            raise ValueError("collision sampling steps must be positive and finite")
        current = dict(joints)
        current_lift = float(lifting_m)
        violations = self.check_state(current, current_lift)
        if violations:
            raise self._violation_error(violations)
        for target in waypoints:
            updates = target.get("joints", {})
            if not isinstance(updates, dict) or updates.keys() - current.keys():
                raise ValueError("each target joint must have an initial position")
            changes = {name: float(value) - current[name] for name, value in updates.items()}
            target_lift = float(target.get("lifting_m", current_lift))
            lift_delta = target_lift - current_lift
            steps = max(1, math.ceil(abs(lift_delta) / sample_lift_m),
                        math.ceil(max(map(abs, changes.values()), default=0) / math.radians(sample_rad_deg)))
            for index in range(1, steps + 1):
                fraction = index / steps
                interp = {**current, **{name: current[name] + fraction * delta for name, delta in changes.items()}}
                violations = self.check_state(interp, current_lift + fraction * lift_delta)
                if violations:
                    raise self._violation_error(violations)
            current.update({name: float(value) for name, value in updates.items()})
            current_lift = target_lift

    def _violation_error(self, violations: List[Dict]) -> ValueError:
        parts = [f"{v['pair'][0]} / {v['pair'][1]}: {v['distance_m']:.4f} m"
                 for v in violations[:3]]
        return ValueError(
            "collision clearance violated; first violation(s):\n  " + "\n  ".join(parts)
        )


if __name__ == "__main__":
    # Self-test with a neutral pose and a folded-arm pose.
    from pathlib import Path
    urdf = Path(__file__).with_name("resource").joinpath("panther.urdf").read_text(encoding="utf-8")
    checker = PantherCollision(urdf, collision_urdf_text=MESH_COLLISION_MODEL_PATH.read_text())
    joints = {name: 0.0 for name in PantherCollision.ARM_JOINT_NAMES}
    v = checker.check_state(joints, 0.5)
    print("neutral pose at lift 0.5:", "CLEAR" if v is None else v)
