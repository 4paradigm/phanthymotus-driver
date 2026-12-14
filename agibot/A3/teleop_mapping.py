"""Relative PICO controller deltas anchored to A3 palm FK; no hardware output.

Algorithm follows G1 RelativeMapping: capture initial head yaw, then rotate
controller translation and rotation deltas into the robot FLU base frame.
No G1 palm offsets or physical controller-to-palm calibration are assumed.
"""
import copy
import math

from common.control.rotation import normalize


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def inverse(q):
    x, y, z, w = normalize(q)
    return (-x, -y, -z, w)


def rotate(q, p):
    q = normalize(q)
    return multiply(multiply(q, (*p, 0.)), inverse(q))[:3]


class RelativeMapping:
    def __init__(self, scale=1.):
        if type(scale) not in (int, float) or not 0 < scale <= 1.:
            raise ValueError("invalid_position_scale")
        self.scale = scale
        self.anchor = None

    def calibrate(self, frame, robot_poses):
        forward = rotate(frame["head_reference"]["orientation_xyzw"], (1., 0., 0.))
        if math.hypot(forward[0], forward[1]) < 1e-3:
            raise ValueError("head_heading_unavailable")
        yaw = math.atan2(forward[1], forward[0])
        alignment = (0., 0., math.sin(-yaw/2), math.cos(-yaw/2))
        self.anchor = (copy.deepcopy(frame), copy.deepcopy(robot_poses), alignment)

    def targets(self, frame):
        if self.anchor is None:
            raise ValueError("geometric_baseline_required")
        original, poses, alignment = self.anchor
        targets = []
        for side, pose in zip(("left", "right"), poses):
            start, current = original[side], frame[side]
            delta = rotate(alignment, tuple(a-b for a, b in zip(current["position"], start["position"])))
            rotation = multiply(normalize(current["orientation_xyzw"]), inverse(start["orientation_xyzw"]))
            rotation = multiply(multiply(alignment, rotation), inverse(alignment))
            orientation = normalize(multiply(rotation, normalize(pose[3:])))
            targets.append(tuple(a+self.scale*b for a, b in zip(pose[:3], delta)) + orientation)
        return tuple(targets)
