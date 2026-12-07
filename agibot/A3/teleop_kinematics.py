"""Offline A3 Ultra palm FK/IK in pelvis_link coordinates, metres and xyzw.

Reuse the repository's Pinocchio CLIK rather than copy G1's ten-joint NLP.
No ROS, hardware publishers, collision checks or execution authorization.
Palm frames are model references, not field-validated tool centre points.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import threading
import xml.etree.ElementTree as ET

from common.control.kinematics import ArmChain


MODEL = Path(__file__).resolve().parent / "resource" / "a3_ultra.urdf"
MODEL_SHA256 = "b4c1c9161f919e12f1be480d2eb41bbc5076669843ac41e3ff60dda299209cc1"
ARM_SUFFIXES = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                "wrist_roll", "wrist_pitch", "wrist_yaw")
JOINT_NAMES = tuple(f"{side}_{name}_joint" for side in ("left", "right") for name in ARM_SUFFIXES)
WAIST_NAMES = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
# High-level v3.3 interface position limits, not URDF motor velocity limits.
POSITION_LIMITS = ((-2.87979, 2.87979), (-.08727, 2.61799), (-2.79253, 2.79253),
                   (-.95993, 1.74533), (-2.79253, 2.79253), (-1.62316, 1.62316),
                   (-1.62316, 1.62316), (-2.87979, 2.87979), (-2.61799, .08727),
                   (-2.79253, 2.79253), (-.95993, 1.74533), (-2.79253, 2.79253),
                   (-1.62316, 1.62316), (-1.62316, 1.62316))


def finite_vector(value, count, name):
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError("invalid_" + name)
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError("invalid_" + name)
    return tuple(float(v) for v in value)


@dataclass(frozen=True)
class IKResult:
    accepted: bool
    reason: str
    joints: tuple | None
    position_errors_m: tuple
    orientation_errors_rad: tuple
    iterations: tuple
    diagnostics: dict | None = None


class A3Kinematics:
    """Strict 14-joint adapter. Callers supply all three waist angles explicitly.

    IK uses a local seed and rejects large branch changes. The seed-distance
    bound is not a velocity limit; a future executor must enforce time limits.
    """

    def __init__(self, *, max_seed_delta=.35):
        if type(max_seed_delta) not in (int, float) or not 0 < max_seed_delta <= .5:
            raise ValueError("invalid_max_seed_delta")
        self.max_seed_delta = float(max_seed_delta)
        self.lock = threading.RLock()
        raw = MODEL.read_bytes()
        if hashlib.sha256(raw).hexdigest() != MODEL_SHA256:
            raise ValueError("a3_model_hash_mismatch")
        root = ET.fromstring(raw)
        joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
        if root.attrib.get("name") != "A3_ULTRA_T2D5":
            raise ValueError("a3_model_variant_mismatch")
        self.limits = []
        for name, (lower, upper) in zip(JOINT_NAMES, POSITION_LIMITS):
            joint = joints[name]
            if joint.attrib["type"] != "revolute":
                raise ValueError("a3_joint_type_mismatch")
            limit = joint.find("limit")
            self.limits.append((max(lower, float(limit.attrib["lower"])),
                                min(upper, float(limit.attrib["upper"]))))
        self.waist_limits = {
            name: (float(joints[name].find("limit").attrib["lower"]),
                   float(joints[name].find("limit").attrib["upper"])) for name in WAIST_NAMES}
        self.chains = tuple(ArmChain(str(MODEL), tip_link=f"{side}_hand_palm_Link",
                                   joint_names=JOINT_NAMES[index*7:(index+1)*7])
                            for index, side in enumerate(("left", "right")))

    def descriptor(self):
        return {"model_sha256": MODEL_SHA256, "base_frame": "pelvis_link",
                "tip_frames": ["left_hand_palm_Link", "right_hand_palm_Link"],
                "joint_names": list(JOINT_NAMES), "units": {"position": "m", "angle": "rad"},
                "quaternion_order": "xyzw", "offline_only": True, "tcp_verified": False,
                "collision_checked": False, "solver": "pinocchio_clik"}

    def _joints(self, values):
        values = finite_vector(values, 14, "arm_joints")
        if any(not lo <= q <= hi for q, (lo, hi) in zip(values, self.limits)):
            raise ValueError("arm_joint_limit")
        return values

    def _waist(self, values):
        if not isinstance(values, dict) or set(values) != set(WAIST_NAMES):
            raise ValueError("complete_waist_state_required")
        result = dict(zip(WAIST_NAMES, finite_vector([values[k] for k in WAIST_NAMES], 3, "waist")))
        if any(not self.waist_limits[name][0] <= q <= self.waist_limits[name][1]
               for name, q in result.items()):
            raise ValueError("waist_joint_limit")
        return result

    @staticmethod
    def _pose(value):
        value = finite_vector(value, 7, "target_pose")
        if abs(sum(v*v for v in value[3:]) - 1.) > .002:
            raise ValueError("invalid_target_quaternion")
        return value

    def forward(self, joints, *, waist):
        q, waist = self._joints(joints), self._waist(waist)
        with self.lock:
            return tuple(chain.forward(q[index*7:(index+1)*7], extra=waist)
                         for index, chain in enumerate(self.chains))

    def solve(self, targets, seed, *, waist):
        q, waist = self._joints(seed), self._waist(waist)
        if not isinstance(targets, (list, tuple)) or len(targets) != 2:
            raise ValueError("dual_arm_targets_required")
        targets = tuple(self._pose(pose) for pose in targets)
        values, positions, rotations, iterations = [], [], [], []
        with self.lock:
            for index, chain in enumerate(self.chains):
                solution, position, rotation, count = chain.solve(
                    targets[index], q[index*7:(index+1)*7], extra=waist)
                values.extend(solution)
                positions.append(position)
                rotations.append(rotation)
                iterations.append(count)
        reason = "accepted"
        if not all(math.isfinite(v) for v in (*values, *positions, *rotations)):
            reason = "nonfinite_solution"
        elif any(p >= 1e-3 for p in positions) or any(r >= 1e-3 for r in rotations):
            reason = "target_unreachable_or_not_converged"
        elif any(not lo <= value <= hi for value, (lo, hi) in zip(values, self.limits)):
            reason = "solution_joint_limit"
        elif max(abs(value - initial) for value, initial in zip(values, q)) > self.max_seed_delta:
            reason = "solution_branch_change"
        accepted = reason == "accepted"
        diagnostics = None
        if all(math.isfinite(v) for v in (*values, *q)):
            changes = [abs(value-initial) for value, initial in zip(values, q)]
            largest = max(range(14), key=changes.__getitem__)
            diagnostics = {"max_seed_delta_rad": changes[largest],
                           "max_seed_delta_joint": JOINT_NAMES[largest],
                           "seed_delta_limit_rad": self.max_seed_delta,
                           "seed_q": list(q), "candidate_q": list(values)}
        return IKResult(accepted, reason, tuple(values) if accepted else None,
                        tuple(positions), tuple(rotations), tuple(iterations), diagnostics)
