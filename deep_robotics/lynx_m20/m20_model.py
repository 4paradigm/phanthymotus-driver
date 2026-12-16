"""Build the M20 joint chain from the vendor's URDF geometry.

Source: DeepRoboticsLab/deep_robotics_model at d87167d022441480821c5b952781b51ff7521b4c,
M20/urdf/M20.urdf. Only the 16 movable joints used by the canvas are included.

BSD 3-Clause License

Copyright (c) 2024, DeepRoboticsLab

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
"""

from math import radians
from xml.etree.ElementTree import Element, SubElement, tostring


LEGS = ("fl", "fr", "hl", "hr")
AXES = ("hipx", "hipy", "knee", "wheel")
JOINT_NAMES = tuple(f"{leg}_{axis}_joint" for leg in LEGS for axis in AXES)

# Invert pub_pos = (q - POS_OFFSET_RAD) * JOINT_DIR from DeepRoboticsLab/sdk_deploy
# at aebe93a7db39ecfec01af40ba269b8456b733d94, M20 mujoco_simulation_ros2.py.
JOINT_DIRECTIONS = (1, 1, -1, 1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, 1, -1)
JOINT_OFFSETS = tuple(map(radians, (-25, 229, 160, 0, 25, -131, -200, 0,
                                   -25, -229, -160, 0, 25, 131, 200, 0)))


def kinematic_urdf():
    robot = Element("robot", name="M20")
    SubElement(robot, "link", name="base_link")
    for leg in LEGS:
        x = 1 if leg[0] == "f" else -1
        y = 1 if leg[1] == "l" else -1
        offsets = ((x * 0.3141, y * 0.0685, 0), (0, 0, 0),
                   (0, y * 0.0984, -0.25), (0, y * 0.059676, -0.25))
        limits = ((-0.436, 0.611) if y == 1 else (-0.611, 0.436),
                  (-2.583, 2.286) if x == 1 else (-2.286, 2.583),
                  (-2.792, 2.809) if x == 1 else (-2.809, 2.792))
        parent = "base_link"
        for axis, xyz, limit in zip(AXES, offsets, (*limits, None)):
            child = f"{leg}_{axis}"
            SubElement(robot, "link", name=child)
            kind = "continuous" if axis == "wheel" else "revolute"
            joint = SubElement(robot, "joint", name=f"{child}_joint", type=kind)
            SubElement(joint, "parent", link=parent)
            SubElement(joint, "child", link=child)
            SubElement(joint, "origin", xyz=" ".join(map(str, xyz)))
            SubElement(joint, "axis", xyz="-1 0 0" if axis == "hipx" else "0 -1 0")
            if limit is None:
                SubElement(joint, "limit", effort="21.6", velocity="79.3")
            else:
                lower, upper = map(str, limit)
                SubElement(joint, "limit", lower=lower, upper=upper, effort="76.4", velocity="22.4")
            parent = child
    return tostring(robot, encoding="unicode")
