"""Panther URDF collision geometry with envelopes for untracked assemblies."""

from itertools import combinations
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import coal
import numpy as np
import pinocchio as pin


ARM_JOINTS = {side: tuple(f"joint_{prefix}{i}" for i in range(8))
              for side, prefix in (("left", "la"), ("right", "ra"))}
DEFAULT_MESH_DIR = "/opt/phanthy-motus/data/pmm_urdf/meshes"
ARM_LINKS = {side: tuple(f"link_{prefix}{i}" for i in range(8))
             for side, prefix in (("left", "la"), ("right", "ra"))}


def collision_enabled(settings):
    enabled = settings.get("enabled", True)
    if type(enabled) is not bool:
        raise ValueError("collision.enabled must be true or false")
    return enabled


def _collision_xml(urdf, links, mesh_dir):
    """Keep the tracked links' collision elements, resolving vendor mesh URIs."""
    root = ET.fromstring(urdf)
    seen = set()
    for link in root.findall("link"):
        name = link.get("name")
        for collision in link.findall("collision"):
            if name not in links:
                link.remove(collision)
                continue
            seen.add(name)
            mesh = collision.find("geometry/mesh")
            if mesh is None:
                continue
            uri = mesh.get("filename", "")
            filename = uri.removeprefix("package://pmm_urdf/meshes/")
            if filename == uri or filename in ("", ".", "..") or Path(filename).name != filename:
                raise ValueError(f"unsupported Panther collision mesh URI: {uri}")
            path = mesh_dir / filename
            if not path.is_file():
                raise ValueError(f"Panther collision mesh missing: {path}")
            mesh.set("filename", str(path))
    if missing := links - seen:
        raise ValueError(f"Panther URDF collision geometry missing: {', '.join(sorted(missing))}")
    return ET.tostring(root, encoding="unicode")


class PantherCollision:
    def __init__(self, urdf, clearance_m=0.02, floor_z_m=0.0):
        self.clearance = float(clearance_m)
        self.floor = float(floor_z_m)
        if not math.isfinite(self.clearance) or self.clearance <= 0 or not math.isfinite(self.floor):
            raise ValueError("invalid collision clearance or floor height")
        self.model = pin.buildModelFromXML(urdf)
        self.data = self.model.createData()
        self.neutral = pin.neutral(self.model)
        self.base_id = self._frame("base_link")
        self.indices = {}
        for name in (*ARM_JOINTS["left"], *ARM_JOINTS["right"], "body_joint"):
            if not self.model.existJointName(name):
                raise ValueError(f"collision model missing joint: {name}")
            joint = self.model.joints[self.model.getJointId(name)]
            if joint.nq != 1:
                raise ValueError(f"expected single-axis collision joint: {name}")
            self.indices[name] = joint.idx_q
        link_keys = {"base_link": "base", "body_link": "body",
                     "link_front_lidar": "front_lidar", "link_behind_lidar": "rear_lidar"}
        for side, links in ARM_LINKS.items():
            link_keys.update({link: f"{side}:{i}" for i, link in enumerate(links)})
        mesh_dir = Path(os.environ.get("PANTHER_COLLISION_MESH_DIR", DEFAULT_MESH_DIR)).resolve()
        xml = _collision_xml(urdf, set(link_keys), mesh_dir)
        geometry = pin.buildGeomFromUrdfString(self.model, xml, pin.GeometryType.COLLISION)
        self.shapes = {}
        groups = {key: [] for key in link_keys.values()}
        for obj in geometry.geometryObjects:
            key = link_keys[self.model.frames[obj.parentFrame].name]
            shape = obj.geometry
            shape.computeLocalAABB()
            local = self.model.frames[obj.parentFrame].placement.inverse() * obj.placement
            name = obj.name
            groups[key].append(name)
            self.shapes[name] = (obj.parentFrame, shape, local,
                                 shape.aabb_local.min_.copy(), shape.aabb_local.max_.copy())
        if any(not names for names in groups.values()):
            raise ValueError("Panther URDF collision geometry did not load for every tracked link")

        # Wheel steering, head pose and finger pose are not in the planner snapshot.
        self._box("wheel_sweep", "base_link", (0, 0, .15), (.65, .51, .30))
        self._box("head", "body_link", (.06, 0, .27), (.31, .28, .35))
        for side in ARM_LINKS:
            key = f"{side}:gripper"
            self._box(key, f"{side}_connector", (0, 0, -.049), (.11, .15, .125))
            groups[key] = [key]
        for key in ("wheel_sweep", "head"):
            groups[key] = [key]
        self.arm_shapes = {side: [f"{side}:{i}" for i in range(8)] + [f"{side}:gripper"]
                           for side in ARM_LINKS}
        self.floor_shapes = {name for keys in self.arm_shapes.values()
                             for key in keys for name in groups[key]}

        # These prototype exemptions cover overlapping shoulder/wrist housing
        # envelopes. Review them against CAD or measured geometry before use.
        # All other cross-arm pairs, including both grippers, remain checked.
        self.pairs = [(a, b) for a in self.arm_shapes["left"] for b in self.arm_shapes["right"]
                      if (a, b) != ("left:0", "right:0")]
        for names in self.arm_shapes.values():
            for i, j in combinations(range(len(names)), 2):
                if j - i > 1 and (i, j) not in ((0, 2), (5, 7), (5, 8), (6, 8)):
                    self.pairs.append((names[i], names[j]))
            for i, name in enumerate(names):
                for body in ("base", "body", "front_lidar", "rear_lidar", "wheel_sweep", "head"):
                    if not (body == "body" and i < 2):
                        self.pairs.append((name, body))
        self.pairs = [(a, b) for first, second in self.pairs
                      for a in groups[first] for b in groups[second]]
        self.distance_request = coal.DistanceRequest()
        self.distance_result = coal.DistanceResult()

    def _frame(self, name):
        index = self.model.getFrameId(name)
        if index >= len(self.model.frames):
            raise ValueError(f"collision model missing frame: {name}")
        return index

    def _box(self, key, frame, center, size):
        extent = np.array(size) / 2
        self.shapes[key] = (self._frame(frame), coal.Box(*size),
                            pin.SE3(np.eye(3), np.array(center, dtype=float)),
                            -extent, extent)

    def check_state(self, joints, lifting_m):
        """Raise on insufficient clearance, including the offending pair."""
        lift = float(lifting_m)
        if not 0.0 <= lift <= 0.8:
            raise ValueError("collision check requires lifting in [0.0, 0.8] m")
        q = self.neutral.copy()
        for name, index in self.indices.items():
            value = lift if name == "body_joint" else joints.get(name)
            if value is None or not math.isfinite(value):
                raise ValueError(f"missing or invalid collision feedback: {name}")
            q[index] = value
        pin.framesForwardKinematics(self.model, self.data, q)
        base_from_world = self.data.oMf[self.base_id].inverse()
        transforms = {}
        for key, (index, _, local, lower, upper) in self.shapes.items():
            pose = base_from_world * self.data.oMf[index] * local
            transforms[key] = coal.Transform3s(pose.rotation, pose.translation)
            if key in self.floor_shapes:
                z = pose.rotation[2]
                bottom = pose.translation[2] + z @ np.where(z >= 0, lower, upper)
                self._require_clearance(key, "floor", bottom - self.floor)
        for first, second in self.pairs:
            self.distance_result.clear()
            distance = coal.distance(self.shapes[first][1], transforms[first],
                                     self.shapes[second][1], transforms[second],
                                     self.distance_request, self.distance_result)
            self._require_clearance(first, second, distance)

    def _require_clearance(self, first, second, distance):
        if not math.isfinite(distance) or distance < self.clearance:
            raise ValueError(f"collision clearance {first} / {second}: "
                             f"{distance:.4f} m < {self.clearance:.4f} m")

    def check_path(self, joints, lifting_m, waypoints):
        """Check staged positions, including intermediate linear samples.

        Each waypoint has all 16 arm angles (rad) and the lifting position (m).
        Reject simultaneous arm/lift motion: their independent controllers have
        no common interpolation contract.
        """
        names = (*ARM_JOINTS["left"], *ARM_JOINTS["right"])
        self.check_state(joints, lifting_m)
        start = np.array([joints[name] for name in names])
        height = float(lifting_m)
        for index, point in enumerate(waypoints, 1):
            goal = np.array([point["joints_rad"][name] for name in names])
            next_height = float(point["lifting_m"])
            if not np.isfinite(goal).all() or not 0.0 <= next_height <= 0.8:
                raise ValueError(f"invalid collision waypoint {index}")
            travel = float(np.max(np.abs(goal - start)))
            lift_travel = abs(next_height - height)
            if travel > 1e-9 and lift_travel > 1e-9:
                raise ValueError(f"collision segment {index} mixes arm and lift motion")
            samples = max(1, math.ceil(travel / math.radians(1)), math.ceil(lift_travel / .005))
            for i in range(1, samples + 1):
                t = i / samples
                try:
                    self.check_state(dict(zip(names, start + t * (goal - start))),
                                     height + t * (next_height - height))
                except ValueError as exc:
                    raise ValueError(f"segment {index} sample {i}/{samples}: {exc}") from exc
            start, height = goal, next_height
