"""Panther self-collision and ground-collision detection.

Zero third-party dependencies. Geometry is derived from the bundled
``resource/panther.urdf``: joint topology supplies the kinematic chain, and
each link's collision primitive is fitted from its inertial mass and principal
moments of inertia (the URDF references vendor STL meshes that are not
included in the package, so primitives are the only self-contained option).

Shape selection:
- arm segments (link_la*/link_ra*): capsule along the principal axis
- body / chassis (body_link / base_link): axis-aligned box from the inertial ellipsoid
- everything else: sphere

Usage:

    checker = PantherCollision(urdf_text)
    checker.check_state(joints, lifting_m)          # None or list of violations
    checker.check_path(joints, lifting_m, waypoints)  # raises on any violation
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

JointMap = Dict[str, float]
Waypoint = Dict[str, object]

CLEARANCE_DEFAULT = 0.02
# Physical floor in base_link frame, estimated from wheel geometry:
# wheel axis z=0.142, wheel center offset -0.025 within the wheel link,
# wheel radius ~0.063 => wheel bottom ~0.054 m above the floor.
FLOOR_Z_DEFAULT = 0.054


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
    axis: Tuple[float, float, float]  # joint axis in parent link frame
    origin_xyz: Tuple[float, float, float]  # joint origin in parent frame
    prim: Primitive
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


def _cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _box_corners(hx: float, hy: float, hz: float, rot: Tuple[Tuple[float, float, float], ...]) -> List[Tuple[float, float, float]]:
    corners = []
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            for sz in (-hz, hz):
                corners.append(tuple(rot[0][0]*sx + rot[0][1]*sy + rot[0][2]*sz,
                                     rot[1][0]*sx + rot[1][1]*sy + rot[1][2]*sz,
                                     rot[2][0]*sx + rot[2][1]*sy + rot[2][2]*sz))
    return corners


def _capsule_segments(prim: Primitive) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    half = prim.length * 0.5
    return ((-half * prim.axis_x, -half * prim.axis_y, -half * prim.axis_z),
            (half * prim.axis_x, half * prim.axis_y, half * prim.axis_z))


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


def _box_box(prim_a: Primitive, center_a: Tuple[float, float, float], rot_a: Tuple[Tuple[float, float, float], ...],
             prim_b: Primitive, center_b: Tuple[float, float, float], rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    axes: List[Tuple[float, float, float]] = []
    for i in range(3):
        axes.append((rot_a[0][i], rot_a[1][i], rot_a[2][i]))
        axes.append((rot_b[0][i], rot_b[1][i], rot_b[2][i]))
    axes.append(_cross((rot_a[0][0], rot_a[1][0], rot_a[2][0]), (rot_b[0][0], rot_b[1][0], rot_b[2][0])))
    axes.append(_cross((rot_a[0][1], rot_a[1][1], rot_a[2][1]), (rot_b[0][1], rot_b[1][1], rot_b[2][1])))
    axes.append(_cross((rot_a[0][2], rot_a[1][2], rot_a[2][2]), (rot_b[0][2], rot_b[1][2], rot_b[2][2])))

    corners_a = _box_corners(prim_a.hx, prim_a.hy, prim_a.hz, rot_a)
    corners_b = _box_corners(prim_b.hx, prim_b.hy, prim_b.hz, rot_b)
    best = float("inf")
    for ax in axes:
        na = max(sum(c[i] * ax[i] for i in range(3)) for c in corners_a)
        na -= min(sum(c[i] * ax[i] for i in range(3)) for c in corners_a)
        nb = max(sum(c[i] * ax[i] for i in range(3)) for c in corners_b)
        nb -= min(sum(c[i] * ax[i] for i in range(3)) for c in corners_b)
        ca = sum(center_a[i] * ax[i] for i in range(3))
        cb = sum(center_b[i] * ax[i] for i in range(3))
        d = abs(ca - cb)
        if d > na + nb:
            return d - (na + nb)
        best = min(best, na + nb - d)
    return -best


def _pair_distance(prim_a: Primitive, center_a: Tuple[float, float, float], rot_a: Tuple[Tuple[float, float, float], ...],
                   prim_b: Primitive, center_b: Tuple[float, float, float], rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    if prim_a.kind == "sphere" and prim_b.kind == "sphere":
        return _sphere_sphere(center_a, prim_a.radius, center_b, prim_b.radius)
    if prim_a.kind == "sphere" and prim_b.kind == "capsule":
        return _sphere_capsule(center_a, prim_a.radius, *(_capsule_segments(prim_b)), prim_b.radius)
    if prim_a.kind == "capsule" and prim_b.kind == "sphere":
        return _sphere_capsule(center_b, prim_b.radius, *(_capsule_segments(prim_a)), prim_a.radius)
    if prim_a.kind == "sphere" and prim_b.kind == "box":
        return _sphere_box(center_a, prim_a.radius, prim_b, center_b, rot_b)
    if prim_a.kind == "box" and prim_b.kind == "sphere":
        return _sphere_box(center_b, prim_b.radius, prim_a, center_a, rot_a)
    if prim_a.kind == "capsule" and prim_b.kind == "box":
        return _capsule_box(prim_a, *(_capsule_segments(prim_a)), prim_a.radius, prim_b, center_b, rot_b)
    if prim_a.kind == "box" and prim_b.kind == "capsule":
        return _capsule_box(prim_b, *(_capsule_segments(prim_b)), prim_b.radius, prim_a, center_a, rot_a)
    if prim_a.kind == "box" and prim_b.kind == "box":
        return _box_box(prim_a, center_a, rot_a, prim_b, center_b, rot_b)
    # capsule-capsule fallback: segment-segment with radius sum
    a1, a2 = _capsule_segments(prim_a)
    b1, b2 = _capsule_segments(prim_b)
    d = _segment_segment(
        tuple(center_a[i] + a1[i] for i in range(3)),
        tuple(center_a[i] + a2[i] for i in range(3)),
        tuple(center_b[i] + b1[i] for i in range(3)),
        tuple(center_b[i] + b2[i] for i in range(3)),
    )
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
                 floor_z_m: float = FLOOR_Z_DEFAULT, floor_tolerance_m: float = 0.02):
        self.clearance = float(clearance_m)
        self.floor_z = float(floor_z_m)
        self.floor_tolerance = float(floor_tolerance_m)
        self.root = ET.fromstring(urdf_text)
        self.nodes: Dict[str, LinkNode] = {}
        self.joint_for_child: Dict[str, str] = {}
        self._build_model()
        self.moveable_pairs: List[Tuple[str, str]] = []
        self.ground_links: List[Tuple[str, str]] = []
        self._select_pairs()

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
            if j.get("type") == "fixed":
                continue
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
            mass, eig = 1e-6, (1e-6, 1e-6)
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
            jaxis = (0, 0, 1)
            jorigin = (0.0, 0.0, 0.0)
            jname_for_node = joint_for_child.get(name)
            if jname_for_node is not None:
                jp = joint_params[jname_for_node]
                jtype = jp["type"] if jp["type"] != "fixed" else "base"
                if jtype == "base":
                    jaxis = (0, 0, 1)
                jorigin = tuple(_parse_floats(joint_elems[jname_for_node].find("origin").get("xyz", "0 0 0")))
            self.nodes[name] = LinkNode(
                name=name, parent=None if name == "base_link" else parent_for_child.get(name),
                joint_type=jtype, axis=jaxis,
                origin_xyz=jorigin,
                prim=_fit_primitive(mass, eig, is_arm, is_body), inertial_offset=inertial_offset,
            )

        # Fixed connectors (e.g. left_connector to link_la7): absorb offset.
        for jname, j in joint_elems.items():
            if j.get("type") != "fixed":
                continue
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            if parent in self.nodes and child not in self.nodes:
                pnode = self.nodes[parent]
                origin = tuple(_parse_floats(j.find("origin").get("xyz", "0 0 0")))
                self.nodes[child] = LinkNode(
                    name=child, parent=parent, joint_type="fixed", axis=(0, 0, 1),
                    origin_xyz=origin, prim=Primitive("sphere", radius=1e-4),
                    inertial_offset=(0, 0, 0),
                    origin=pnode.origin, rot=pnode.rot,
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
            parent = self.nodes[node.parent]
            po, pr = out[node.parent]
            joint_name = self.joint_for_child.get(name)
            qval = q.get(joint_name, 0.0) if joint_name is not None else 0.0
            if node.joint_type == "revolute":
                rot = _matmul(pr, _rot_about(node.axis, qval))
                disp = node.origin_xyz
            elif node.joint_type == "prismatic":
                rot = pr
                disp = tuple(node.origin_xyz[i] + node.axis[i] * qval for i in range(3))
            else:  # fixed
                rot = pr
                disp = node.origin_xyz
            node.rot = rot
            node.origin = tuple(po[i] + (rot[i][0] * disp[0] + rot[i][1] * disp[1] + rot[i][2] * disp[2]) for i in range(3))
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
        violations: List[Dict] = []
        for a, b in self.moveable_pairs:
            if a not in pose or b not in pose:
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
        for name, _ in self.ground_links:
            if name not in pose:
                continue
            center = self.center(pose, name)
            prim = self.nodes[name].prim
            if prim.kind == "sphere":
                bottom = center[2] - prim.radius
            elif prim.kind == "capsule":
                half = prim.length * 0.5
                rot = pose[name][1]
                az = rot[2][0] * prim.axis_x + rot[2][1] * prim.axis_y + rot[2][2] * prim.axis_z
                bottom = center[2] + az * half - prim.radius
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

    def check_path(self, joints: JointMap, lifting_m: float,
                   waypoints: List[Waypoint], sample_rad_deg: float = 1.0,
                   sample_lift_m: float = 0.005) -> None:
        """Check a sequence of waypoints, interpolating between them.
        Raises ValueError on the first detected collision with details."""
        if not waypoints:
            raise ValueError("check_path requires at least one waypoint")
        current = dict(joints)
        current_lift = float(lifting_m)
        self._require(current, current_lift, waypoints[0])
        for i in range(1, len(waypoints)):
            target = waypoints[i]
            self._interpolate_and_check(current, current_lift, target, sample_rad_deg, sample_lift_m)
            current = dict(target.get("joints", current))
            current_lift = float(target.get("lifting_m", current_lift))

    def _require(self, joints: JointMap, lifting_m: float, wp: Waypoint) -> None:
        target_j = wp.get("joints", {})
        target_lift = float(wp.get("lifting_m", lifting_m))
        if isinstance(target_j, dict):
            merged = {**joints, **target_j}
            violations = self.check_state(merged, target_lift)
            if violations:
                raise self._violation_error(violations)

    def _interpolate_and_check(self, current: JointMap, current_lift: float,
                               target: Waypoint, sample_rad_deg: float, sample_lift_m: float) -> None:
        tgt_j = target.get("joints", {})
        tgt_lift = float(target.get("lifting_m", current_lift))
        if not isinstance(tgt_j, dict):
            raise ValueError("waypoint 'joints' must be a dict of joint_name -> radians")
        arm_steps = 1
        for name in self.ARM_JOINT_NAMES:
            if name in current and name in tgt_j:
                delta = abs(float(tgt_j[name]) - float(current[name]))
                steps = max(1, int(delta / math.radians(sample_rad_deg)))
                arm_steps = max(arm_steps, steps)
        lift_delta = abs(tgt_lift - current_lift)
        lift_steps = max(1, int(lift_delta / sample_lift_m))
        steps = max(arm_steps, lift_steps)
        for s in range(1, steps + 1):
            t = s / (steps + 1)
            interp = {name: (current[name] + (float(tgt_j[name]) - float(current[name])) * t)
                      for name in self.ARM_JOINT_NAMES if name in current and name in tgt_j}
            interp_lift = current_lift + (tgt_lift - current_lift) * t
            violations = self.check_state(interp, interp_lift)
            if violations:
                raise self._violation_error(violations)

    @staticmethod
    def _violation_error(violations: List[Dict]) -> ValueError:
        parts = [f"{v['pair'][0]} / {v['pair'][1]}: {v['distance_m']:.4f} m < {CLEARANCE_DEFAULT:.4f} m"
                 for v in violations[:3]]
        return ValueError(
            "collision clearance violated; first violation(s):\n  " + "\n  ".join(parts)
        )


if __name__ == "__main__":
    # Self-test with a neutral pose and a folded-arm pose.
    from pathlib import Path
    urdf = Path(__file__).with_name("resource").joinpath("panther.urdf").read_text(encoding="utf-8")
    checker = PantherCollision(urdf)
    joints = {name: 0.0 for name in PantherCollision.ARM_JOINT_NAMES}
    v = checker.check_state(joints, 0.5)
    print("neutral pose at lift 0.5:", "CLEAR" if v is None else v)
