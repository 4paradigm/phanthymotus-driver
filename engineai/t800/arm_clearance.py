"""Batched T800 self-clearance in metres for a fixed measured body pose.

Use the bundled URDF collision primitives. Arm boxes are conservatively
covered by overlapping spheres, body boxes retain their orientation.
This is a sampled approximation without tools or external obstacles.
"""
from numbers import Real
from xml.etree import ElementTree

import numpy as np

from control import T800_JOINT_GROUPS, T800_JOINT_INDEX
from teleop_kinematics import BASE_LINK, DEFAULT_URDF_PATH, T800ArmKinematics, rpy_to_rot, urdf_rotation


def _vector(element, key):
    return np.array(element.get(key, "0 0 0").split(), dtype=float)


class ArmClearance:
    def __init__(self):
        joints = T800ArmKinematics._parse_urdf(DEFAULT_URDF_PATH)
        self._joints = list(joints.values())  # serial_t800 is in parent-first order
        self._arms = T800_JOINT_GROUPS["arms"]
        self._body = tuple(i for i in T800_JOINT_INDEX.values() if i not in self._arms)
        self._spheres, self._boxes = [], []
        groups = []
        for link in ElementTree.parse(DEFAULT_URDF_PATH).iterfind("link"):
            name = link.get("name")
            joint = joints.get(name)
            if joint and joint.joint_type == "fixed":
                joint = joints[joint.parent]
            index = T800_JOINT_INDEX[joint.name] if joint else None
            arm = index in self._arms
            # Only neighbours within each arm assembly are exempt. The shoulder
            # pitch/roll share a socket, and each wrist is fixed to its forearm.
            group = index + int(index in (13, 18)) if arm else None
            for part in link.findall("collision"):
                shape, = part.find("geometry")
                if shape.tag == "mesh" and name.startswith("LINK_ANKLE_ROLL_"):
                    # Foot meshes aren't distributed. Use an estimated envelope.
                    self._spheres.append((name, np.array([0., 0., -.05]), .15))
                    groups.append(None)
                    continue
                origin = part.find("origin")
                p = _vector(origin, "xyz")
                if shape.tag == "sphere":
                    self._spheres.append((name, p, float(shape.get("radius"))))
                    groups.append(group)
                elif shape.tag == "box":
                    size = _vector(shape, "size")
                    rot = rpy_to_rot(_vector(origin, "rpy"))
                    if not arm:
                        self._boxes.append((name, p, rot, size / 2))
                        continue
                    # Cover each <= 5 cm slice with its circumscribed sphere.
                    count = int(np.ceil(size[2] / .05))
                    size[2] /= count
                    for i in range(count):
                        z = (i - (count - 1) / 2) * size[2]
                        self._spheres.append((name, p + rot[:, 2] * z, np.linalg.norm(size) / 2))
                        groups.append(group)
                else:
                    raise ValueError(f"unsupported T800 geometry on {name}")
        self._moving = [i for i, group in enumerate(groups) if group is not None]
        self._radii = np.array([r for _, _, r in self._spheres])
        self._i, self._j = np.array([
            (i, j) for i in self._moving for j, group in enumerate(groups)
            if group is None or (i < j and abs(groups[i] - group) > 1)
        ]).T

    def clearance(self, q, body):
        return float(self.clearances([q], body)[0])

    def clearances(self, samples, body):
        """Each row replaces J13–J22. Never assume missing body joints are zero."""
        samples = np.asarray(samples, dtype=float)
        if samples.ndim != 2 or samples.shape[1] != 10 or not np.isfinite(samples).all():
            raise ValueError("expected finite T800 arm samples of shape (n, 10)")
        if not isinstance(body, dict):
            raise ValueError("expected T800 joint measurements indexed by joint number")
        angles = {}
        for i in self._body:
            value = body.get(i)
            if isinstance(value, bool) or not isinstance(value, Real) or not np.isfinite(value):
                raise ValueError(f"missing or invalid T800 joint J{i:02d}")
            angles[i] = value
        # Bound temporary arrays for long, repeated trajectories.
        gaps = np.empty(len(samples))
        for first in range(0, len(samples), 256):
            gaps[first:first + 256] = self._batch(samples[first:first + 256], angles)
        return gaps

    def _batch(self, samples, angles):
        angles.update(zip(self._arms, samples.T))
        frames = {BASE_LINK: (np.zeros(3), np.eye(3))}
        for joint in self._joints:
            pos, rot = frames[joint.parent]
            pos = pos + rot @ joint.xyz
            rot = rot @ joint.rot
            if joint.joint_type == "revolute":
                rot = rot @ urdf_rotation(joint.axis, angles[T800_JOINT_INDEX[joint.name]])
            frames[joint.child] = pos, rot

        centers = np.empty((len(self._spheres), len(samples), 3))
        for i, (name, xyz, _) in enumerate(self._spheres):
            pos, rot = frames[name]
            centers[i] = pos + rot @ xyz
        delta = centers[self._i] - centers[self._j]
        distance = np.sqrt(np.einsum("ijk,ijk->ij", delta, delta))
        gap = (distance - (self._radii[self._i] + self._radii[self._j])[:, None]).min(axis=0)
        moving = centers[self._moving]
        for name, xyz, local_rot, half in self._boxes:
            pos, rot = frames[name]
            local = (moving - (pos + rot @ xyz)) @ (rot @ local_rot)
            d = np.abs(local) - half
            signed = np.linalg.norm(np.maximum(d, 0), axis=-1) + np.minimum(d.max(axis=-1), 0)
            gap = np.minimum(gap, (signed - self._radii[self._moving, None]).min(axis=0))
        return gap
