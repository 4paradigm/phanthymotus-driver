"""Contact hypotheses for a parallel jaw. Local +Z approaches, Y closes."""

from dataclasses import dataclass
from math import atan2, cos, pi, radians, sin

import numpy as np

from .kinematics import quaternion
from .scene import Scene

OPEN_LIMIT = 70.0  # model only, mm
SIDE_ALLOWANCE = 5.0


@dataclass
class Grasp:
    point: np.ndarray
    rotation: np.ndarray
    width: float

    @property
    def opening(self):
        return self.width + 2 * SIDE_ALLOWANCE

    @property
    def pre(self):
        return self.point - 65 * self.rotation[:, 2]

    def describe(self):
        delta = self.rotation[:, 1] * self.width / 2
        return {
            "tcp_mm": self.point,
            "quaternion_xyzw": quaternion(self.rotation),
            "approach": self.rotation[:, 2],
            "closing_axis": self.rotation[:, 1],
            "pregrasp_mm": self.pre,
            "contacts_mm": [self.point - delta, self.point + delta],
            "contact_mm": self.width,
            "open_mm": self.opening,
        }


def _orientation(azimuth, tilt):
    y = np.array([-sin(azimuth), cos(azimuth), 0.0])
    z = np.array([cos(azimuth) * cos(tilt), sin(azimuth) * cos(tilt), -sin(tilt)])
    return np.column_stack((np.cross(y, z), y, z))


def propose(scene: Scene):
    radial = atan2(scene.center[1], scene.center[0])
    if scene.shape == "cup":
        # Tangent closing direction, pads below the rim and above the foot.
        for tilt in (18, 26):
            for offset in (0, -24, 24, -39, 39):
                rot = _orientation(radial + radians(offset), radians(tilt))
                point = scene.center + [0, 0, 0.08 * scene.size[2]]
                yield Grasp(point, rot, scene.size[0])
    elif scene.shape == "sphere":
        for offset in (0, -45, 45, 90, -90):
            yield Grasp(scene.center, _orientation(radial + radians(offset), pi / 2), scene.size[0])
    else:
        # Search both wrist orientations across the two long faces.
        for flip in (0, pi):
            yield Grasp(scene.center, _orientation(scene.yaw + flip, pi / 2), scene.size[1])
