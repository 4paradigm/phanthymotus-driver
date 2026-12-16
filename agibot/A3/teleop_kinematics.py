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

from .teleop_local_ik import LocalArmChain
from common.control.rotation import angle_between, slerp_limit


MODEL = Path(__file__).resolve().parent / "resource" / "a3_ultra_t3d0_arms.urdf"
MODEL_SHA256 = "f487dff52faf527bf2d0a926a7e1b3d2779777be810678c846daee5a8707261e"
SOURCE_MODEL_SHA256 = "051ac9ffc2fb6c66197fe0c220e474ec73bb5d889e085eba453965c395b8a99d"
TIP_FRAMES = ("left_palm_Link", "right_palm_Link")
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


def load_arm_model():
    """Verify the T3D0 model and intersect URDF limits with the A3 interface."""
    raw = MODEL.read_bytes()
    if hashlib.sha256(raw).hexdigest() != MODEL_SHA256:
        raise ValueError("a3_model_hash_mismatch")
    root = ET.fromstring(raw)
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    if root.attrib.get("name") != "A3_ULTRA_T3D0":
        raise ValueError("a3_model_variant_mismatch")
    limits = []
    for name, (lower, upper) in zip(JOINT_NAMES, POSITION_LIMITS):
        joint = joints[name]
        if joint.attrib["type"] != "revolute":
            raise ValueError("a3_joint_type_mismatch")
        limit = joint.find("limit")
        limits.append((max(lower, float(limit.attrib["lower"])),
                       min(upper, float(limit.attrib["upper"]))))
    return joints, tuple(limits)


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
    bound applies to IK. The executor limits reference changes over time.
    """

    def __init__(self, *, max_seed_delta=.35):
        if type(max_seed_delta) not in (int, float) or not 0 < max_seed_delta <= .5:
            raise ValueError("invalid_max_seed_delta")
        self.max_seed_delta = float(max_seed_delta)
        self.lock = threading.RLock()
        joints, limits = load_arm_model()
        self.limits = list(limits)
        self.waist_limits = {
            name: (float(joints[name].find("limit").attrib["lower"]),
                   float(joints[name].find("limit").attrib["upper"])) for name in WAIST_NAMES}
        parents = {j.find("child").get("link"): j for j in joints.values()}
        self.reach = []
        for side in ("left", "right"):
            link, length = f"{side}_palm_Link", 0.
            while True:
                joint = parents[link]
                if joint.get("name") == f"{side}_shoulder_pitch_joint":
                    break
                origin = joint.find("origin")
                xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()] if origin is not None else [0.]*3
                length += math.sqrt(sum(v*v for v in xyz))
                link = joint.find("parent").get("link")
            self.reach.append(length)
        self.chains = tuple(LocalArmChain(str(MODEL), tip_link=TIP_FRAMES[index],
                                   joint_names=JOINT_NAMES[index*7:(index+1)*7])
                            for index, side in enumerate(("left", "right")))

    def descriptor(self):
        return {"model_sha256": MODEL_SHA256, "source_model_sha256": SOURCE_MODEL_SHA256,
                "variant": "A3_ULTRA_T3D0", "base_frame": "pelvis_link",
                "tip_frames": list(TIP_FRAMES),
                "joint_names": list(JOINT_NAMES), "units": {"position": "m", "angle": "rad"},
                "quaternion_order": "xyzw", "offline_only": True, "tcp_verified": False,
                "collision_checked": False, "solver": "pinocchio_bounded_clik"}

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
                limits = self.limits[index*7:(index+1)*7]
                solution, position, rotation, count = chain.solve_bounded(
                    targets[index], q[index*7:(index+1)*7], extra=waist,
                    lower=[pair[0] for pair in limits], upper=[pair[1] for pair in limits],
                    seed_radius=self.max_seed_delta)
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

    def solve_reference(self, targets, seed, *, waist,
                        translation_step_limit_m=.002, rotation_step_limit_rad=.02):
        """Generate a bounded feasible reference, never claim the full goal reached.

        Like G1's requested-vs-executable target distinction, the full operator
        goal is retained in diagnostics. Unlike its five-DOF weighted NLP, A3
        uses geometric continuation from the provided seed FK with unchanged
        strict IK residual gates.
        """
        if (type(translation_step_limit_m) not in (int, float)
                or not 0 < translation_step_limit_m <= .1
                or type(rotation_step_limit_rad) not in (int, float)
                or not 0 < rotation_step_limit_rad <= .5):
            raise ValueError("invalid_reference_step_limit")
        q, waist = self._joints(seed), self._waist(waist)
        if not isinstance(targets, (list, tuple)) or len(targets) != 2:
            raise ValueError("dual_arm_targets_required")
        requested = tuple(self._pose(p) for p in targets)
        measured = self.forward(q, waist=waist)
        # Necessary geometric reach bound, independent of IK convergence. Do not
        # turn a wildly unreachable input into an accepted tiny movement.
        with self.lock:
            for index, chain in enumerate(self.chains):
                config = chain._configuration(q[index*7:(index+1)*7], waist)
                chain._pin.forwardKinematics(chain._model, chain._data, config)
                shoulder = chain._model.getJointId(f'{("left", "right")[index]}_shoulder_pitch_joint')
                origin = chain._data.oMi[shoulder].translation
                distance = math.sqrt(sum((a-float(b))**2 for a, b in zip(requested[index][:3], origin)))
                if distance > self.reach[index]+1e-9:
                    return self.solve(requested, q, waist=waist)
        fraction = 1.
        for start, goal in zip(measured, requested):
            distance = math.sqrt(sum((a-b)**2 for a, b in zip(start[:3], goal[:3])))
            angle = angle_between(start[3:], goal[3:])
            if distance > 0:
                fraction = min(fraction, translation_step_limit_m/distance)
            if angle > 0:
                fraction = min(fraction, rotation_step_limit_rad/angle)
        # Common fraction preserves the coupled dual-arm goal direction.
        for reduction in (1., .5, .25):
            part = fraction*reduction
            references = []
            for start, goal in zip(measured, requested):
                angle = angle_between(start[3:], goal[3:])
                orientation = goal[3:] if part >= 1. or angle < 1e-12 else slerp_limit(
                    start[3:], goal[3:], angle*part)[0]
                references.append(tuple(a+part*(b-a) for a, b in zip(start[:3], goal[:3]))+tuple(orientation))
            result = self.solve(references, q, waist=waist)
            diagnostic = dict(result.diagnostics or {})
            diagnostic["reference"] = {"fraction": part, "requested_targets": requested,
                "reference_targets": references, "requested_goal_reached": False,
                "translation_step_limit_m": float(translation_step_limit_m),
                "rotation_step_limit_rad": float(rotation_step_limit_rad)}
            if result.accepted:
                achieved = self.forward(result.joints, waist=waist)
                position_errors = [math.sqrt(sum((a-b)**2 for a, b in zip(p[:3], t[:3])))
                                   for p, t in zip(achieved, requested)]
                rotation_errors = [angle_between(p[3:], t[3:]) for p, t in zip(achieved, requested)]
                diagnostic["reference"].update(requested_position_errors_m=position_errors,
                    requested_orientation_errors_rad=rotation_errors,
                    requested_goal_reached=(max(position_errors) < .001 and max(rotation_errors) < .001))
            result = IKResult(result.accepted, result.reason, result.joints, result.position_errors_m,
                              result.orientation_errors_rad, result.iterations, diagnostic)
            if result.accepted:
                return result
        return result
