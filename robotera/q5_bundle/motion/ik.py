"""Pinocchio/CasADi inverse kinematics for the fixed Q5 dual-arm profile.

Direct port of the G1_23 solver shape in ``unitree/g1/motion/ik.py``: seven
joints per arm (14 total), the same bounded-least-squares pose objective, the
same weighted moving filter and the same "reachability belongs to the solved
pose" rejection rule. Only the model, joint names and locked set differ.

The bundled URDF also carries ``<mujoco>`` and ``<ros2_control>`` blocks. Those
are valid for the vendor stack but are removed before Pinocchio parses the
file, the same way the skeleton card strips them.
"""

from __future__ import annotations

import copy
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np

ARM_JOINT_NAMES = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_arm_yaw_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_arm_yaw_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
)

DOF = len(ARM_JOINT_NAMES)
STRIP_TAGS = {"mujoco", "ros2_control"}
EE_LINKS = {"left": "left_hand_ee_link", "right": "right_hand_ee_link"}


def sanitized_urdf(path: str | Path) -> str:
    """Return URDF text without vendor-only root blocks."""
    root = ET.parse(str(path)).getroot()
    for element in list(root):
        if element.tag in STRIP_TAGS:
            root.remove(element)
    return ET.tostring(root, encoding="unicode")


class PinocchioIk:
    """Fourteen-joint dual-arm IK with the G1 pose cost and torque-free model."""

    def __init__(self, urdf_path: str | Path, *, palm_frames=None, locked_joints=None,
                 pr152_objective=False):
        try:
            import casadi
            import pinocchio as pin
            from pinocchio import casadi as cpin
        except (ImportError, OSError) as exc:
            raise RuntimeError(
                "Q5 IK requires Pinocchio built with CasADi support, casadi and numpy; "
                "see the Q5 Dockerfile"
            ) from exc

        path = Path(urdf_path).resolve()
        if not path.is_file():
            raise RuntimeError(f"Q5 URDF is missing: {path}")

        try:
            text = sanitized_urdf(path)
            with tempfile.TemporaryDirectory(prefix="q5-ik-urdf-") as directory:
                clean = Path(directory) / "q5_model.urdf"
                clean.write_text(text)
                model = pin.buildModelFromUrdf(str(clean))
        except RuntimeError:
            raise
        except Exception as exc:
            raise RuntimeError(f"failed to load Q5 IK model: {exc}") from exc

        if not locked_joints:
            raise ValueError("q5_locked_joint_mapping")
        q0 = pin.neutral(model)
        lock_ids = []
        for name, value in locked_joints.items():
            if not model.existJointName(name):
                raise ValueError("q5_locked_joint_missing")
            joint = model.joints[model.getJointId(name)]
            if type(value) not in (int, float) or not np.isfinite(value):
                raise ValueError("q5_locked_joint_limit")
            # Continuous joints expose -inf/+inf limits, so the same compare
            # rejects out-of-range revolute values without a special case.
            if not model.lowerPositionLimit[joint.idx_q] <= value <= model.upperPositionLimit[joint.idx_q]:
                raise ValueError("q5_locked_joint_limit")
            q0[joint.idx_q] = value
            lock_ids.append(model.getJointId(name))

        reduced = pin.buildReducedModel(model, lock_ids, q0)
        actual_names = tuple(str(name) for name in list(reduced.names)[1:])
        if reduced.nq != DOF or reduced.nv != DOF or actual_names != ARM_JOINT_NAMES:
            raise RuntimeError(
                "Q5 reduced model contract mismatch: "
                f"nq={reduced.nq}, nv={reduced.nv}, joints={actual_names}"
            )

        offsets = []
        for side in ("left", "right"):
            pose = (palm_frames or {}).get(side) or {
                "position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]}
            from .kinematics import transform
            offsets.append(pin.SE3(transform(pose)))
        self._left_offset, self._right_offset = offsets

        self._pin = pin
        self._casadi = casadi
        self._model = reduced
        self._data = reduced.createData()
        self._lock = threading.Lock()
        self._history: deque[np.ndarray] = deque(maxlen=4)
        self._last_q = np.zeros(DOF)
        self._ready = False
        self._last_rejection = None
        self._last_solution = None
        self._strict_position = not pr152_objective
        self._warmup_ms: float | None = None

        self._left_frame = reduced.getFrameId(EE_LINKS["left"])
        self._right_frame = reduced.getFrameId(EE_LINKS["right"])

        cmodel = cpin.Model(reduced)
        cdata = cmodel.createData()
        cq = casadi.SX.sym("q", reduced.nq, 1)
        ctf_l = casadi.SX.sym("tf_l", 4, 4)
        ctf_r = casadi.SX.sym("tf_r", 4, 4)
        cpin.framesForwardKinematics(cmodel, cdata, cq)
        left_frame = self._left_frame
        right_frame = self._right_frame
        translation_error = casadi.Function(
            "q5_translation_error",
            [cq, ctf_l, ctf_r],
            [casadi.vertcat(
                cdata.oMf[left_frame].translation - ctf_l[:3, 3],
                cdata.oMf[right_frame].translation - ctf_r[:3, 3],
            )],
        )

        def rotation_log(rotation):
            # Same ARM64 safeguard as the G1 solver: log3's symbolic acos
            # derivative can be NaN near identity.
            small = casadi.trace(rotation) > 3.0 - 1e-6
            skew = casadi.vertcat(rotation[2, 1] - rotation[1, 2],
                                  rotation[0, 2] - rotation[2, 0],
                                  rotation[1, 0] - rotation[0, 1]) / 2
            sin2 = casadi.sumsqr(skew)
            safe_rotation = casadi.if_else(
                small, casadi.DM([[0, -1, 0], [1, 0, 0], [0, 0, 1]]), rotation)
            return casadi.if_else(small, skew * (1 + sin2 / 6 + 3 * sin2 ** 2 / 40),
                                  cpin.log3(safe_rotation))

        rotation_error = casadi.Function(
            "q5_rotation_error",
            [cq, ctf_l, ctf_r],
            [casadi.vertcat(
                rotation_log(cdata.oMf[left_frame].rotation @ ctf_l[:3, :3].T),
                rotation_log(cdata.oMf[right_frame].rotation @ ctf_r[:3, :3].T),
            )],
        )

        opti = casadi.Opti()
        var_q = opti.variable(reduced.nq)
        var_q_last = opti.parameter(reduced.nq)
        param_left = opti.parameter(4, 4)
        param_right = opti.parameter(4, 4)
        opti.subject_to(opti.bounded(
            reduced.lowerPositionLimit,
            var_q,
            reduced.upperPositionLimit,
        ))
        opti.minimize(
            50.0 * casadi.sumsqr(translation_error(var_q, param_left, param_right))
            + 0.5 * casadi.sumsqr(rotation_error(var_q, param_left, param_right))
            + (0.02 if pr152_objective else 0.0) * casadi.sumsqr(var_q)
            + 0.1 * casadi.sumsqr(var_q - var_q_last)
        )
        # Seven joints per arm can satisfy a full six-DOF pose, but the strict
        # mode must still refuse a solution that misses the requested point.
        if self._strict_position:
            position_error = translation_error(var_q, param_left, param_right)
            for start in range(0, DOF, 7):
                opti.subject_to(
                    casadi.sumsqr(position_error[start:start + 3]) <= .0149 ** 2)
        opti.solver("ipopt", {
            "expand": True,
            "detect_simple_bounds": True,
            "calc_lam_p": False,
            "print_time": False,
            "ipopt.sb": "yes",
            "ipopt.print_level": 0,
            "ipopt.max_iter": 30,
            "ipopt.max_cpu_time": 0.065,
            "ipopt.tol": 1e-4,
            "ipopt.acceptable_tol": 5e-4,
            "ipopt.acceptable_iter": 5,
            "ipopt.warm_start_init_point": "yes",
            "ipopt.derivative_test": "none",
            "ipopt.jacobian_approximation": "exact",
        })
        self._opti = opti
        self._var_q = var_q
        self._var_q_last = var_q_last
        self._param_left = param_left
        self._param_right = param_right

    def ready(self) -> bool:
        """Return true only after one real IPOPT solve has succeeded."""

        with self._lock:
            return self._ready

    def reset(self, current_joint_positions) -> None:
        """Discard filter/seed state at every safe session boundary."""

        current = self._validated_vector(current_joint_positions, "current q")
        with self._lock:
            self._history.clear()
            self._last_q = current.copy()

    def current_targets(self, current_joint_positions):
        """Return measured left/right EE transforms for a zero-motion self-test."""

        current = self._validated_vector(current_joint_positions, "current q")
        with self._lock:
            left, right = self._current_targets_locked(current)
            return left.copy(), right.copy()

    def warm_up(self, current_joint_positions, current_joint_velocities) -> dict:
        """Cold-load IPOPT by solving the measured current end-effector pose."""

        current_q = self._validated_vector(current_joint_positions, "current q")
        current_dq = self._validated_vector(current_joint_velocities, "current dq")
        started = time.monotonic()
        with self._lock:
            self._ready = False
            self._warmup_ms = None
            left, right = self._current_targets_locked(current_q)
            self._history.clear()
            self._last_q = current_q.copy()
        try:
            solved_q, _ = self.solve(left, right, current_q, current_dq)
        except Exception:
            with self._lock:
                self._ready = False
            raise
        elapsed_ms = max(0.0, (time.monotonic() - started) * 1000.0)
        if np.max(np.abs(np.asarray(solved_q) - current_q)) > 0.5:
            raise RuntimeError("Q5 IK warm-up diverged from measured posture")
        with self._lock:
            self._ready = True
            self._warmup_ms = elapsed_ms
            return {"ready": True, "warmup_ms": round(elapsed_ms, 3)}

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "ready": self._ready,
                "warmup_ms": (
                    None if self._warmup_ms is None else round(self._warmup_ms, 3)
                ),
                "history_depth": len(self._history),
                "last_rejection": copy.deepcopy(self._last_rejection),
                "last_solution": copy.deepcopy(self._last_solution),
            }

    def solve(self, left, right, current_q, current_dq):
        left = self._validated_transform(left, "left target")
        right = self._validated_transform(right, "right target")
        current_q = self._validated_vector(current_q, "current q")
        self._validated_vector(current_dq, "current dq")
        with self._lock:
            self._opti.set_initial(self._var_q, current_q)
            self._opti.set_value(self._var_q_last, current_q)
            self._opti.set_value(self._param_left, left)
            self._opti.set_value(self._param_right, right)
            try:
                solution = self._opti.solve()
            except RuntimeError as exc:
                try:
                    stats = self._opti.stats()
                except RuntimeError:
                    stats = {}
                self._last_rejection = {
                    "code": "ik_not_converged",
                    "monotonic_ns": time.monotonic_ns(),
                    "measured_q": current_q.tolist(),
                    "targets": [left.tolist(), right.tolist()],
                    "solver_status": stats.get("return_status", "unavailable"),
                    "iterations": stats.get("iter_count"),
                }
                raise ValueError("ik_not_converged") from exc
            raw_q = np.asarray(solution.value(self._var_q), dtype=float).reshape(DOF)
            if not np.all(np.isfinite(raw_q)):
                raise RuntimeError("Q5 IK returned non-finite joints")
            # Reachability belongs to the solved pose, not filter tracking lag.
            actual = self._current_targets_locked(raw_q)
            position_errors = [float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
                               for a, b in zip(actual, (left, right))]
            if self._strict_position and any(error > .015 for error in position_errors):
                self._last_rejection = {
                    "code": "ik_target_unreachable",
                    "monotonic_ns": time.monotonic_ns(),
                    "measured_q": current_q.tolist(),
                    "targets": [left.tolist(), right.tolist()],
                    "raw_q": raw_q.tolist(),
                    "position_error_m": position_errors,
                    "orientation_error_rad": [float(np.linalg.norm(
                        self._pin.log3(b[:3, :3].T @ a[:3, :3])))
                        for a, b in zip(actual, (left, right))],
                }
                raise ValueError("ik_target_unreachable")
            self._last_solution = {
                "position_error_m": position_errors,
                "position_policy": "strict_15mm" if self._strict_position else "pr152_weighted_pose",
            }
            self._history.append(raw_q.copy())
            # Upstream WeightedMovingFilter weights newest->oldest as
            # [0.4, 0.3, 0.2, 0.1]. During warm-up, normalize the prefix.
            weights = np.array([0.4, 0.3, 0.2, 0.1])[: len(self._history)]
            newest_first = np.stack(tuple(reversed(self._history)))
            q = np.sum(newest_first * (weights / weights.sum())[:, None], axis=0)
            self._last_q = q.copy()
            return q, None

    def _current_targets_locked(self, current_q: np.ndarray):
        self._pin.framesForwardKinematics(self._model, self._data, current_q)
        left_pose = self._data.oMf[self._left_frame] * self._left_offset
        right_pose = self._data.oMf[self._right_frame] * self._right_offset
        left = np.eye(4)
        right = np.eye(4)
        left[:3, :3] = np.asarray(left_pose.rotation, dtype=float)
        left[:3, 3] = np.asarray(left_pose.translation, dtype=float).reshape(3)
        right[:3, :3] = np.asarray(right_pose.rotation, dtype=float)
        right[:3, 3] = np.asarray(right_pose.translation, dtype=float).reshape(3)
        return left, right

    @staticmethod
    def _validated_vector(value, name: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (DOF,) or not np.all(np.isfinite(result)):
            raise ValueError(f"{name} must be a finite {DOF}-joint vector")
        return result

    @staticmethod
    def _validated_transform(value, name: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (4, 4) or not np.all(np.isfinite(result)):
            raise ValueError(f"{name} must be a finite 4x4 transform")
        if not np.allclose(result[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
            raise ValueError(f"{name} must be homogeneous")
        determinant = float(np.linalg.det(result[:3, :3]))
        if not np.isclose(determinant, 1.0, atol=1e-3):
            raise ValueError(f"{name} rotation must have determinant one")
        return result


__all__ = ["ARM_JOINT_NAMES", "DOF", "PinocchioIk", "sanitized_urdf"]
