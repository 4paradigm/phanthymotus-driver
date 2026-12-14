"""Continuous clearance for Panther's position-only point-to-point arm goals."""

import math
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from itertools import combinations
from pathlib import Path
from urllib.parse import unquote, urlparse

import fcl
import numpy as np
from scipy.spatial.transform import Rotation


CLEARANCE = 0.0
# Resolve ambiguous contact geometrically; this is not a time limit.
RESOLUTION = 0.00005
MESH_ROOT = Path("/opt/vendor-ros-share")
MESH_PACKAGES = {"mh3_description", "pmm_urdf"}


def _vector(text):
    return np.array([float(value) for value in text.split()])


def _origin(element):
    origin = element.find("origin")
    transform = np.eye(4)
    if origin is not None:
        transform[:3, 3] = _vector(origin.get("xyz", "0 0 0"))
        transform[:3, :3] = Rotation.from_euler("xyz", _vector(origin.get("rpy", "0 0 0"))).as_matrix()
    return transform


def _stl(uri):
    parsed = urlparse(uri)
    if parsed.scheme == "package":
        relative = Path(parsed.netloc) / unquote(parsed.path.lstrip("/"))
    elif parsed.scheme == "file" and not parsed.netloc:
        relative = Path(unquote(parsed.path)).relative_to("/opt/ros/humble/share")
    else:
        raise ValueError(f"unsupported Panther collision mesh: {uri}")
    if len(relative.parts) < 3 or relative.parts[0] not in MESH_PACKAGES or relative.parts[1] != "meshes":
        raise ValueError(f"unsupported Panther collision mesh path: {uri}")
    package_meshes = MESH_ROOT / relative.parts[0] / "meshes"
    path = (MESH_ROOT / relative).resolve()
    path.relative_to(package_meshes)
    data = path.read_bytes()
    if len(data) >= 84 and len(data) == 84 + 50 * struct.unpack_from("<I", data, 80)[0]:
        dtype = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
        return np.frombuffer(data, dtype=dtype, offset=84)["vertices"].reshape(-1, 3)
    return np.array([[float(v) for v in line.split()[1:]] for line in data.decode().splitlines()
                     if line.lstrip().startswith("vertex ")])


def _triangle_mesh(vertices):
    if len(vertices) < 3 or len(vertices) % 3 or not np.isfinite(vertices).all():
        raise ValueError("invalid collision STL triangles")
    points, indices = np.unique(vertices, axis=0, return_inverse=True)
    faces = np.ascontiguousarray(indices.reshape(-1, 3), dtype=np.int32)
    center = (points.min(axis=0) + points.max(axis=0)) * 0.5
    radius = float(np.linalg.norm(points - center, axis=1).max())
    model = fcl.BVHModel()
    model.beginModel(len(points), len(faces))
    model.addSubModel(points, faces)
    model.endModel()
    return model, center, radius


@dataclass
class Joint:
    parent: str
    name: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray
    mimic: tuple | None


@dataclass
class Shape:
    link: str
    local: np.ndarray
    geometry: object
    center: np.ndarray
    radius: float
    chain: tuple
    reach: dict


class ArmCollision:
    def __init__(self, urdf):
        root = ET.fromstring(urdf)
        self.joints = {}
        for element in root.findall("joint"):
            kind = element.attrib["type"]
            axis_node = element.find("axis")
            axis = _vector(axis_node.get("xyz", "1 0 0") if axis_node is not None else "1 0 0")
            if kind in ("revolute", "continuous", "prismatic"):
                norm = float(np.linalg.norm(axis))
                if not math.isfinite(norm) or norm == 0:
                    raise ValueError(f"invalid collision joint axis: {element.attrib['name']}")
                axis /= norm
            mimic = element.find("mimic")
            self.joints[element.find("child").attrib["link"]] = Joint(
                element.find("parent").attrib["link"], element.attrib["name"], kind,
                _origin(element), axis,
                None if mimic is None else (mimic.attrib["joint"], float(mimic.get("multiplier", 1)),
                                            float(mimic.get("offset", 0))),
            )
        links = {link.attrib["name"] for link in root.findall("link")}
        roots = links - self.joints.keys()
        if len(roots) != 1:
            raise ValueError(f"collision model must have one root link, found {sorted(roots)}")
        self.root_link = next(iter(roots))
        self.by_name = {joint.name: joint for joint in self.joints.values()}
        self.shapes = []
        for link in root.findall("link"):
            name = link.attrib["name"]
            chain = self._chain(name)
            # Wheels and their hubs sit below the chassis skin; they are not
            # part of the upper-body arm self-collision model.
            if name.startswith(("link_fl_", "link_fr_", "link_bl_", "link_br_")):
                continue
            for collision in link.findall("collision"):
                local = _origin(collision)
                geometry = collision.find("geometry")[0]
                kind = geometry.tag
                center = np.zeros(3)
                if kind == "mesh":
                    mesh = _stl(geometry.attrib["filename"]) * _vector(geometry.get("scale", "1 1 1"))
                    obj, center, radius = _triangle_mesh(mesh)
                elif kind == "box":
                    size = _vector(geometry.attrib["size"])
                    obj, radius = fcl.Box(*size), float(np.linalg.norm(size) / 2)
                elif kind == "sphere":
                    radius = float(geometry.attrib["radius"])
                    obj = fcl.Sphere(radius)
                elif kind == "cylinder":
                    radius, length = float(geometry.attrib["radius"]), float(geometry.attrib["length"])
                    obj, radius = fcl.Cylinder(radius, length), math.hypot(radius, length / 2)
                else:
                    raise ValueError(f"unsupported collision geometry {name}: {kind}")
                reach = {}
                extent = radius + float(np.linalg.norm(local[:3, :3] @ center + local[:3, 3]))
                for child in reversed(chain):
                    joint = self.joints[child]
                    reach[joint.name] = 1.0 if joint.kind == "prismatic" else extent
                    # body_joint is the only prismatic joint in a checked arm chain;
                    # its travel is upstream of all arm joints.
                    if joint.kind == "prismatic":
                        extent += 1.0
                    extent += float(np.linalg.norm(joint.origin[:3, 3]))
                self.shapes.append(Shape(name, local, obj, center, radius, chain, reach))
        if not self.shapes:
            raise ValueError("Panther collision model has no geometry")
        self.pairs = []
        for i, j in combinations(range(len(self.shapes)), 2):
            a, b = self.shapes[i], self.shapes[j]
            common = 0
            for left, right in zip(a.chain, b.chain):
                if left != right:
                    break
                common += 1
            # Ignore pairs joined by a single articulated joint (including
            # fixed adapters). Retain all other pairs that depend on an arm.
            relative = [self.joints[child] for child in a.chain[common:] + b.chain[common:]
                        if self.joints[child].kind != "fixed"]
            if len(relative) > 1 and any(self._arm(joint.name) for joint in relative):
                self.pairs.append((i, j, common))
        if not self.pairs:
            raise ValueError("Panther collision model has no arm collision pairs")
        self.request = fcl.DistanceRequest()
        self.contact_request = fcl.CollisionRequest(num_max_contacts=1)

    @staticmethod
    def _arm(name):
        return "left" if name.startswith("joint_la") else "right" if name.startswith("joint_ra") else None

    def _chain(self, link):
        chain = []
        while link in self.joints:
            if link in chain:
                raise ValueError("cyclic collision model")
            chain.append(link)
            link = self.joints[link].parent
        if link != self.root_link:
            raise ValueError(f"unexpected collision model root: {link}")
        return tuple(reversed(chain))

    def _objects(self, positions, indices):
        transforms = {self.root_link: np.eye(4)}

        def position(joint):
            if joint.mimic is None:
                value = float(positions[joint.name])
            else:
                master, multiplier, offset = joint.mimic
                value = position(self.by_name[master]) * multiplier + offset
            if not math.isfinite(value):
                raise ValueError(f"invalid position for {joint.name}")
            return value

        objects = {}
        for i in indices:
            shape = self.shapes[i]
            for child in shape.chain:
                if child in transforms:
                    continue
                joint = self.joints[child]
                motion = np.eye(4)
                if joint.kind in ("revolute", "continuous"):
                    motion[:3, :3] = Rotation.from_rotvec(joint.axis * position(joint)).as_matrix()
                elif joint.kind == "prismatic":
                    motion[:3, 3] = joint.axis * position(joint)
                elif joint.kind != "fixed":
                    raise ValueError(f"unsupported collision joint {joint.name}: {joint.kind}")
                transforms[child] = transforms[joint.parent] @ joint.origin @ motion
            pose = transforms[shape.link] @ shape.local
            rotation = np.ascontiguousarray(pose[:3, :3])
            translation = np.ascontiguousarray(pose[:3, 3])
            objects[i] = (rotation @ shape.center + translation,
                          fcl.CollisionObject(shape.geometry, fcl.Transform(rotation, translation)))
        return objects

    def collision(self, start, finish):
        """Return the first unsafe link pair, or None when the full sweep is clear.

        Each arm independently progresses from zero to one. This covers any
        relative start delay of the two position-only spline goals.
        """
        deltas = {name: float(target) - float(start[name]) for name, target in finish.items()}
        if any(not math.isfinite(delta) or not self._arm(name) for name, delta in deltas.items()):
            raise ValueError("invalid arm sweep coordinates")
        weights = []
        for i, j, common in self.pairs:
            speeds = [0.0, 0.0]
            for shape in (self.shapes[i], self.shapes[j]):
                for child in shape.chain[common:]:
                    name = self.joints[child].name
                    delta = deltas.get(name, 0.0)
                    if delta:
                        speeds[self._arm(name) == "right"] += abs(delta) * shape.reach[name]
            weights.append((i, j, speeds[0], speeds[1]))

        def search(interval, pairs):
            lo, hi, other_lo, other_hi = interval
            left, right = (lo + hi) / 2, (other_lo + other_hi) / 2
            half = ((hi - lo) / 2, (other_hi - other_lo) / 2)
            state = dict(start)
            for name, delta in deltas.items():
                state[name] += delta * (left if self._arm(name) == "left" else right)
            objects = self._objects(state, {index for pair in pairs for index in pair[:2]})
            remaining = []
            axis_extent = [0.0, 0.0]
            for i, j, l_speed, r_speed in pairs:
                first, second = self.shapes[i], self.shapes[j]
                a, a_obj = objects[i]
                b, b_obj = objects[j]
                shifts = l_speed * half[0], r_speed * half[1]
                reach = sum(shifts)
                if np.linalg.norm(a - b) > first.radius + second.radius + CLEARANCE + reach + RESOLUTION:
                    continue
                if fcl.collide(a_obj, b_obj, self.contact_request, fcl.CollisionResult()):
                    return first.link, second.link
                distance = fcl.distance(a_obj, b_obj, self.request, fcl.DistanceResult())
                if not math.isfinite(distance):
                    raise RuntimeError("FCL returned an invalid arm clearance")
                if distance > CLEARANCE + reach + RESOLUTION:
                    continue
                if distance <= CLEARANCE + RESOLUTION or reach <= RESOLUTION:
                    return first.link, second.link
                remaining.append((i, j, l_speed, r_speed))
                axis_extent[0] = max(axis_extent[0], shifts[0])
                axis_extent[1] = max(axis_extent[1], shifts[1])
            if not remaining:
                return None
            if axis_extent[0] >= axis_extent[1]:
                return search((lo, left, other_lo, other_hi), remaining) or search((left, hi, other_lo, other_hi), remaining)
            return search((lo, hi, other_lo, right), remaining) or search((lo, hi, right, other_hi), remaining)

        return search((0.0, 1.0, 0.0, 1.0), weights)
