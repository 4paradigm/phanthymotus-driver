"""G1_23 fixed-hand position tasks on the driver's Pinocchio model.

The teleop solver tracks complete poses and filters across live requests.
Drawing uses only the two hand positions and fits the entire path before
playback. No SDK access or persistent IK state between requests.
"""

from __future__ import annotations

import threading
import numpy as np

from .arm_clearance import ArmClearance
from .ik import ARM_JOINT_NAMES, LOCKED_JOINT_NAMES


def _bounded_step(hessian, gradient, lower, upper, rows, rhs):
    """Minimize the quadratic velocity cost with joint and separation bounds."""
    a = np.asarray(rows).reshape(-1, len(lower))
    b = np.asarray(rhs)

    def feasible(v):
        return (np.isfinite(v).all() and np.all(v >= lower - 1e-9)
                and np.all(v <= upper + 1e-9) and np.all(a @ v >= b - 1e-7))

    velocity = np.linalg.solve(hessian, -gradient)
    if feasible(velocity):
        return velocity
    from scipy.optimize import LinearConstraint, minimize

    result = minimize(lambda v: (.5 * v @ hessian @ v + gradient @ v, hessian @ v + gradient),
                      np.clip(velocity, lower, upper), jac=True, method="SLSQP",
                      bounds=list(zip(lower, upper)),
                      constraints=[LinearConstraint(a, b, np.inf)] if len(a) else [],
                      options={"ftol": 1e-12, "maxiter": 80})
    if not result.success or not feasible(result.x):
        raise ValueError("dual-arm IK infeasible under joint or collision constraints")
    return result.x


class ArmPositionIK:
    """Keep observed body joints for collision checks. Solve only the arms."""

    def __init__(self, xml, names, tips, wrists):
        import pinocchio as pin

        self.pin = pin
        self.model = model = pin.buildModelFromXML(xml)
        if (tuple(names) != ARM_JOINT_NAMES or model.nq != 23 or model.nv != 23
                or set(list(model.names)[1:]) != set(ARM_JOINT_NAMES + LOCKED_JOINT_NAMES)):
            raise ValueError("unexpected G1_23 joint model")
        self.arm = [model.joints[model.getJointId(n)].idx_q for n in names]
        self.body = {n: model.joints[model.getJointId(n)].idx_q for n in LOCKED_JOINT_NAMES}
        self.checker = ArmClearance(xml)
        self.frames = {n: model.getFrameId(n) for n in self.checker.links}
        if max(self.frames.values()) >= model.nframes:
            raise ValueError("missing G1 collision link")
        self.tips, self.wrists = tips, wrists
        # get_pose may run while a job is solving or validating another frame.
        self._local = threading.local()

    def _state(self, q, obs, *, jacobians=False):
        if not hasattr(self._local, "data"):
            self._local.data = self.model.createData()
        data = self._local.data
        full = np.zeros(self.model.nq)
        full[self.arm] = q
        for name, i in self.body.items():
            full[i] = obs.get(name, 0.)
        if not np.isfinite(full).all():
            raise ValueError("invalid G1 joint state")
        if jacobians:
            self.pin.computeJointJacobians(self.model, data, full)
        else:
            self.pin.forwardKinematics(self.model, data, full)
        self.pin.updateFramePlacements(self.model, data)
        return full, data

    def _gaps(self, data, near=False):
        transforms = np.array([data.oMf[i].homogeneous for i in self.frames.values()])
        return self.checker.evaluate(transforms, near=near)

    def clearance(self, q, obs):
        return self._gaps(self._state(q, obs)[1])[0]

    def pose(self, q, obs, *, wrists=False):
        _, data = self._state(q, obs)
        torso = data.oMf[self.frames["torso_link"]]
        tips = np.array([data.oMf[self.frames[n]].translation for n in (self.wrists if wrists else self.tips)])
        return (tips - torso.translation) @ torso.rotation

    def step(self, q, obs, goals, limits, margin):
        """One position-only IK iteration. All Jacobians use world axes."""
        full, data = self._state(q, obs, jacobians=True)
        pin = self.pin
        cache = {}

        def jacobian(name, point):
            if name not in cache:
                j = pin.getFrameJacobian(self.model, data, self.frames[name], pin.WORLD)
                cache[name] = j[:, self.arm]
            j = cache[name]
            return j[:3] + np.cross(j[3:].T, point).T

        torso = data.oMf[self.frames["torso_link"]]
        tips = np.array([data.oMf[self.frames[n]].translation for n in self.tips])
        error = goals @ torso.rotation.T + torso.translation - tips
        j = np.vstack([jacobian(n, p) for n, p in zip(self.tips, tips)])
        rows, rhs = [], []
        for a, b, pa, pb, normal, gap in self._gaps(data, near=True)[1]:
            row = normal @ (jacobian(b, pb) - jacobian(a, pa))
            if np.linalg.norm(row) > 1e-8:
                rows.append(row)
                rhs.append(-4. * (gap - margin - .002))

        # Penalize joints near their stops and avoid whipping the lighter
        # wrists through the null space. Use the actual model mass matrix.
        lo, hi, speed = limits
        mass = np.diag(pin.crba(self.model, data, full))[self.arm]
        weight = np.clip(mass / np.median(mass), .25, 200.)
        u = np.clip((q - lo) / (hi - lo), .02, .98)
        weight /= 4 * u * (1 - u)
        sigma = np.linalg.svd(j, compute_uv=False)[-1]
        damping = .002 + .015 * np.exp(-(sigma / .025)**2)
        h = j.T @ j + np.diag(damping * weight / weight.mean() / speed**2)
        dt = .12
        v = _bounded_step(h, -8 * (j.T @ error.ravel()), np.maximum(-speed, (lo - q) / dt),
                          np.minimum(speed, (hi - q) / dt), rows, rhs)
        return np.clip(q + dt * v, lo, hi)
