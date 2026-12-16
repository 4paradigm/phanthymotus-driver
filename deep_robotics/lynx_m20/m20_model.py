"""M20 encoder calibration and canvas model."""

from functools import cache
from math import radians
from pathlib import Path


LEGS = ("fl", "fr", "hl", "hr")
AXES = ("hipx", "hipy", "knee", "wheel")
JOINT_NAMES = tuple(f"{leg}_{axis}_joint" for leg in LEGS for axis in AXES)

# Invert pub_pos = (q - POS_OFFSET_RAD) * JOINT_DIR from DeepRoboticsLab/sdk_deploy
# at aebe93a7db39ecfec01af40ba269b8456b733d94, M20 mujoco_simulation_ros2.py.
JOINT_DIRECTIONS = (1, 1, -1, 1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, 1, -1)
JOINT_OFFSETS = tuple(map(radians, (-25, 229, 160, 0, 25, -131, -200, 0,
                                   -25, -229, -160, 0, 25, 131, 200, 0)))


@cache
def kinematic_urdf():
    return (Path(__file__).parent / "resource" / "M20.urdf").read_text(encoding="utf-8")
