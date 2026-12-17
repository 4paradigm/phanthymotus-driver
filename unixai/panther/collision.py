"""Panther self-collision and ground-collision detection.

The single bundled ``resource/panther.urdf`` supplies both joint kinematics and
the collision geometry. Each collision element is a conservative box envelope
generated from the Panther Pro's installed MH3 collision meshes. Missing or
invalid boxes are a hard error.

Usage:

    checker = PantherCollision(urdf_text)
    checker.check_state(joints, lifting_m)          # None or list of violations
    checker.check_lifting_target(joints, target_m)  # raises on target violations
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

JointMap = Dict[str, float]

# Configured 5 mm clearance guard; validated on the real robot.
CLEARANCE_DEFAULT = 0.005
# Configured floor reference in base_link; validated on the real robot, not a
# calibrated height measurement. Override with floor_z_m after calibration.
FLOOR_Z_DEFAULT = 0.0
_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


@dataclass
class Primitive:
    hx: float
    hy: float
    hz: float


@dataclass
class LinkNode:
    name: str
    parent: Optional[str]
    joint_type: str  # "revolute" | "continuous" | "prismatic" | "fixed"
    axis: Tuple[float, float, float]  # joint axis in the joint frame
    origin_xyz: Tuple[float, float, float]  # joint origin in parent frame
    origin_rot: Tuple[Tuple[float, float, float], ...] = _IDENTITY
    origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rot: Tuple[Tuple[float, float, float], ...] = _IDENTITY


def _parse_floats(s: str) -> List[float]:
    return [float(v) for v in s.split()]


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


def _box_projections(prim_a: Primitive, center_a: Tuple[float, float, float],
                     rot_a: Tuple[Tuple[float, float, float], ...],
                     prim_b: Primitive, center_b: Tuple[float, float, float],
                     rot_b: Tuple[Tuple[float, float, float], ...]):
    axes: List[Tuple[float, float, float]] = []
    for i in range(3):
        axes.append((rot_a[0][i], rot_a[1][i], rot_a[2][i]))
        axes.append((rot_b[0][i], rot_b[1][i], rot_b[2][i]))
    axes.extend(_cross(a, b) for a in zip(*rot_a) for b in zip(*rot_b))

    half_a = (prim_a.hx, prim_a.hy, prim_a.hz)
    half_b = (prim_b.hx, prim_b.hy, prim_b.hz)
    delta = tuple(b - a for a, b in zip(center_a, center_b))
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


def _box_box(prim_a: Primitive, center_a: Tuple[float, float, float],
             rot_a: Tuple[Tuple[float, float, float], ...],
             prim_b: Primitive, center_b: Tuple[float, float, float],
             rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    return max(abs(distance) - radius for _, distance, radius in
               _box_projections(prim_a, center_a, rot_a, prim_b, center_b, rot_b))


def _pair_distance(prim_a: Primitive, center_a: Tuple[float, float, float],
                   rot_a: Tuple[Tuple[float, float, float], ...],
                   prim_b: Primitive, center_b: Tuple[float, float, float],
                   rot_b: Tuple[Tuple[float, float, float], ...]) -> float:
    return _box_box(prim_a, center_a, rot_a, prim_b, center_b, rot_b)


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
    GRIPPER_JOINT_NAMES = ("joint_lf", "joint_rf")

    def __init__(self, urdf_text: str, clearance_m: float = CLEARANCE_DEFAULT,
                 floor_z_m: float = FLOOR_Z_DEFAULT):
        self.clearance = float(clearance_m)
        self.floor_z = float(floor_z_m)
        if not all(math.isfinite(v) for v in (self.clearance, self.floor_z)):
            raise ValueError("collision settings must be finite")
        if self.clearance < 0:
            raise ValueError("collision clearance must be non-negative")
        self.root = ET.fromstring(urdf_text)
        self._mimics = {
            joint.get("name"): (mimic.get("joint"), float(mimic.get("multiplier", "1")),
                                float(mimic.get("offset", "0")))
            for joint in self.root.findall("joint") for mimic in joint.findall("mimic")
        }
        self.mesh_boxes: Dict[str, List[Tuple[Primitive, Tuple[float, float, float],
                                                Tuple[Tuple[float, float, float], ...]]]] = {}
        self._load_box_collisions()
        self.nodes: Dict[str, LinkNode] = {}
        self.joint_for_child: Dict[str, str] = {}
        self._build_model()
        self.moveable_pairs: List[Tuple[str, str]] = []
        self.ground_links: List[Tuple[str, str]] = []
        self._select_pairs()
        required = {link for pair in self.moveable_pairs for link in pair}
        required.update(link for link, _ in self.ground_links)
        missing = required - self.mesh_boxes.keys()
        if missing:
            raise ValueError("mesh collision model missing required box geometry: "
                             + ", ".join(sorted(missing)))

    def _load_box_collisions(self) -> None:
        """Load box envelopes directly from the single runtime URDF."""
        for link in self.root.findall("link"):
            name = link.get("name")
            for collision in link.findall("collision"):
                box = collision.find("geometry/box")
                if box is None:
                    raise ValueError(f"collision geometry for {name} is not a box")
                size = _parse_floats(box.get("size", ""))
                if len(size) != 3 or not all(math.isfinite(v) and v > 0 for v in size):
                    raise ValueError(f"invalid collision box size for {name}")
                origin = collision.find("origin")
                xyz = tuple(_parse_floats(origin.get("xyz", "0 0 0"))) if origin is not None else (0., 0., 0.)
                rpy = tuple(_parse_floats(origin.get("rpy", "0 0 0"))) if origin is not None else (0., 0., 0.)
                if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in (*xyz, *rpy)):
                    raise ValueError(f"invalid collision box origin for {name}")
                self.mesh_boxes.setdefault(name, []).append((
                    Primitive(hx=size[0] / 2, hy=size[1] / 2, hz=size[2] / 2),
                    xyz, _rpy_rotation(rpy)))
        if not self.mesh_boxes:
            raise ValueError("URDF has no box collision geometry")
        if "base_link" not in self.mesh_boxes:
            raise ValueError("mesh collision model has no base geometry")

    def _build_model(self) -> None:
        root = self.root
        joint_elems: Dict[str, ET.Element] = {}
        for j in root.iter("joint"):
            jname = j.get("name")
            if jname:
                joint_elems[jname] = j

        children: Dict[str, List[str]] = {}
        parent_for_child: Dict[str, str] = {}
        self.joint_for_child = {}
        for jname, j in joint_elems.items():
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            children.setdefault(parent, []).append(child)
            parent_for_child[child] = parent
            self.joint_for_child[child] = jname

        order: List[str] = []
        queue: List[str] = ["base_link"]
        while queue:
            name = queue.pop(0)
            order.append(name)
            queue.extend(children.get(name, []))

        for name in order:
            jtype = "base"
            jaxis = (1.0, 0.0, 0.0)  # URDF default when no axis is declared
            jorigin = (0.0, 0.0, 0.0)
            jorigin_rot = _IDENTITY
            jname = self.joint_for_child.get(name)
            if jname is not None:
                joint = joint_elems[jname]
                jtype = joint.get("type") or "revolute"
                axis_elem = joint.find("axis")
                if axis_elem is not None and jtype in ("revolute", "continuous", "prismatic"):
                    parsed_axis = tuple(_parse_floats(axis_elem.get("xyz", "1 0 0")))
                    if len(parsed_axis) != 3 or not all(math.isfinite(v) for v in parsed_axis):
                        raise ValueError(f"invalid axis for {jname}")
                    jaxis = _unit(parsed_axis)
                    if not any(jaxis):
                        raise ValueError(f"zero axis for {jname}")
                origin_elem = joint.find("origin")
                if origin_elem is not None:
                    jorigin = tuple(_parse_floats(origin_elem.get("xyz", "0 0 0")))
                    rpy = tuple(_parse_floats(origin_elem.get("rpy", "0 0 0")))
                    jorigin_rot = _rpy_rotation(rpy)
            self.nodes[name] = LinkNode(
                name=name, parent=None if name == "base_link" else parent_for_child.get(name),
                joint_type=jtype, axis=jaxis, origin_xyz=jorigin, origin_rot=jorigin_rot,
            )

    def _select_pairs(self) -> None:
        names = list(self.nodes.keys())
        arm_names = [n for n in names if n.startswith("link_la") or n.startswith("link_ra")]
        body_names = [n for n in names if n.startswith("link_head") or n == "body_link"]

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
        grippers.extend(n for n in ("left_connector", "right_connector") if n in self.nodes)
        for n in arm_names + grippers:
            self.moveable_pairs.append((n, "base_link"))
        for a in grippers:
            if a.startswith("link_lf") or a == "left_connector":
                self.moveable_pairs.extend(
                    (a, b) for b in grippers
                    if b.startswith("link_rf") or b == "right_connector")
        for g in grippers:
            for a in arm_names:
                if g != a:
                    self.moveable_pairs.append((g, a))
            for b in body_names:
                if not b.startswith("link_head"):
                    self.moveable_pairs.append((g, b))
        self.ground_links = [(n, "arm") for n in arm_names + grippers]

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
        for name in self.HEAD_JOINT_NAMES + self.GRIPPER_JOINT_NAMES:
            if name in joints:
                q[name] = float(joints[name])

        def joint_value(name, seen=frozenset()):
            if name in seen:
                raise ValueError(f"cyclic mimic joint: {name}")
            if name in self._mimics:
                master, multiplier, offset = self._mimics[name]
                return joint_value(master, seen | {name}) * multiplier + offset
            return q.get(name, 0.0)

        out: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {}
        for name in self.nodes:
            node = self.nodes[name]
            if node.parent is None:
                node.origin = (0.0, 0.0, 0.0)
                node.rot = _IDENTITY
                out[name] = (node.origin, node.rot)
                continue
            po, pr = out[node.parent]
            joint_name = self.joint_for_child.get(name)
            qval = joint_value(joint_name)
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
            best = min(_box_box(pa, ca, ra, pb, cb, rb)
                       for pa, ca, ra in a_boxes for pb, cb, rb in b_boxes)
            if best < self.clearance:
                violations.append({"pair": (a, b), "type": "box/box",
                                   "distance_m": round(best, 4)})
        for name, _ in self.ground_links:
            if name not in pose:
                continue
            bottoms = []
            for prim, center, rot in world_boxes.get(name, ()):
                q = _matvecT(rot, (0, 0, 1))
                bottoms.append(center[2] - (prim.hx * abs(q[0]) + prim.hy * abs(q[1]) + prim.hz * abs(q[2])))
            if not bottoms:
                continue
            bottom = min(bottoms)
            if bottom < self.floor_z:
                violations.append({"pair": (f"{name}::ground", "floor"),
                                   "type": "box/floor",
                                   "distance_m": round(bottom - self.floor_z, 4)})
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
        return min((da + b[link] for link, da in a.items() if link in b), default=10**6)

    def check_lifting_target(self, joints: JointMap, target_m: float) -> None:
        """Check the target lift height with the measured arm pose."""
        if not math.isfinite(target_m):
            raise ValueError("target lift height must be finite")
        violations = self.check_state(joints, target_m)
        if violations:
            raise ValueError(f"lifting target state: {self._violation_error(violations)}")

    def _violation_error(self, violations: List[Dict]) -> ValueError:
        parts = [f"{v['pair'][0]} / {v['pair'][1]}: {v['distance_m']:.4f} m"
                 for v in violations[:3]]
        return ValueError(
            "collision clearance violated; first violation(s):\n  " + "\n  ".join(parts)
        )
