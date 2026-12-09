"""Mesh-free Panther collision checks in the bundled model's base_link frame.

Prototype envelopes: dimensions/offsets must be checked against the installed
Panther and grippers before enabling this model on hardware.
"""

from itertools import combinations
import math

import coal
import numpy as np
import pinocchio as pin


ARM_JOINTS = {side: tuple(f"joint_{prefix}{i}" for i in range(8))
              for side, prefix in (("left", "la"), ("right", "ra"))}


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
        self.shapes = {}
        self._box("base", "base_link", (0, 0, .15), (.65, .51, .30))
        self._box("column", "base_link", (.14, 0, .37), (.24, .24, .40))
        self._box("slider", "body_link", (-.035, 0, -.15), (.17, .17, .32))
        self._box("chest", "body_link", (-.04, 0, .015), (.22, .34, .23))
        # Fixed envelope for the head's sweep, rather than assuming head zero.
        self._box("head", "body_link", (.06, 0, .27), (.31, .28, .35))
        self.arm_shapes = {}
        for side, prefix in (("left", "la"), ("right", "ra")):
            links = [f"link_{prefix}{i}" for i in range(8)] + [f"{side}_connector"]
            names = []
            for i, (frame, child, radius) in enumerate(zip(
                    links, links[1:], (.063, .058, .051, .049, .048, .044, .039, .038))):
                key = f"{side}:{i}"
                self._segment(key, frame, child, radius)
                names.append(key)
            key = f"{side}:gripper"
            # Envelope intended to contain both fingers across their travel.
            self._box(key, links[-1], (0, 0, -.049), (.11, .15, .125))
            self.arm_shapes[side] = names + [key]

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
                for body in ("base", "column", "slider", "chest", "head"):
                    if not ((body == "chest" and i < 2) or (body == "slider" and i == 0)):
                        self.pairs.append((name, body))
        self.distance_request = coal.DistanceRequest()
        self.distance_result = coal.DistanceResult()

    def _frame(self, name):
        index = self.model.getFrameId(name)
        if index >= len(self.model.frames):
            raise ValueError(f"collision model missing frame: {name}")
        return index

    def _box(self, key, frame, center, size):
        self.shapes[key] = (self._frame(frame), coal.Box(*size),
                            pin.SE3(np.eye(3), np.array(center, dtype=float)),
                            np.array(size) / 2)

    def _segment(self, key, frame, child, radius):
        index = self._frame(frame)
        pin.framesForwardKinematics(self.model, self.data, self.neutral)
        offset = (self.data.oMf[index].inverse() * self.data.oMf[self._frame(child)]).translation
        length = float(np.linalg.norm(offset))
        rotation = np.eye(3)
        if length > 1e-9:
            z = offset / length
            ref = np.eye(3)[int(np.argmin(np.abs(z)))]
            x = np.cross(ref, z)
            x /= np.linalg.norm(x)
            rotation = np.column_stack((x, np.cross(z, x), z))
        shape = coal.Capsule(radius, length) if length > 1e-9 else coal.Sphere(radius)
        self.shapes[key] = (index, shape, pin.SE3(rotation, offset / 2), (radius, length / 2))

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
        for key, (index, _, local, extent) in self.shapes.items():
            pose = base_from_world * self.data.oMf[index] * local
            transforms[key] = coal.Transform3s(pose.rotation, pose.translation)
            if ":" not in key:
                continue  # fixed base is allowed to stand on the ground
            z = abs(pose.rotation[2])
            support = z @ extent if isinstance(extent, np.ndarray) else extent[0] + z[2] * extent[1]
            self._require_clearance(key, "floor", pose.translation[2] - support - self.floor)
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
