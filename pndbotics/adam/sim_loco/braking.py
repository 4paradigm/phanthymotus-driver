"""Contact-aware stopping controller for the flat-ground Adam Pro simulation."""
import mujoco
import numpy as np
import osqp
from scipy import sparse
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


STEP_TIME = 0.15
SOLVE_PERIOD = 0.005
SOLE_HEIGHT = 0.009
CORNERS = np.array([[1, 1, -1], [1, -1, -1], [-1, 1, -1], [-1, -1, -1]])
# Use the inner, ankle-supported part of a sole when planning a recovery step.
SUPPORT = np.array([[-0.100, -0.035], [-0.100, 0.035], [0.065, -0.035], [0.065, 0.035]])


def support_margin(points, xy):
    """Positive inside the convex support polygon, in metres."""
    faces = ConvexHull(points).equations
    return -np.max(faces[:, :2] @ xy + faces[:, 2])


def yaw_matrix(angle):
    return Rotation.from_euler('z', angle).as_matrix()


class BrakingController:
    """Capture the current motion with joint torques and ground contact alone."""

    def __init__(self, robot):
        self.robot = robot
        self.model, self.data = model, data = robot.model, robot.data
        self.soles = robot.soles
        self.foot_bodies = model.geom_bodyid[self.soles]
        self.dofs = np.r_[np.arange(6), robot.vel]
        self.joint_hold = data.qpos[robot.pos].copy()
        self.pelvis_target = data.qpos[:3].copy()
        self.com_target = data.subtree_com[robot.pelvis].copy()
        self.pelvis_target[2] -= 0.025
        self.com_target[2] -= 0.025
        self.heading = yaw_matrix(robot.pose()[3])
        self.foot_targets = data.geom_xpos[self.soles].copy()
        self.foot_targets[:, 2] = SOLE_HEIGHT
        self.foot_rotations = [yaw_matrix(np.arctan2(data.geom_xmat[g, 3], data.geom_xmat[g, 0]))
                               for g in self.soles]
        self.start_time = data.time
        self.swing = self.plan_step()
        anchors = self.foot_targets[:, :2].copy()
        if self.swing is not None:
            index, _, landing = self.swing
            anchors[index] = landing[:2]
        # Settle the torso over the final support area, including after a backward step.
        offset = anchors.mean(axis=0) - 0.018 * self.heading[:2, 0] - self.com_target[:2]
        distance = np.linalg.norm(offset)
        if distance > 1e-8:
            self.com_target[:2] += offset * min(0.45, 0.055 / distance)
            self.pelvis_target[:2] += offset * min(0.30, 0.012 / distance)

        self.joint_kp = np.r_[np.tile([20, 20, 30, 25, 20, 15], 2), np.full(3, 115), np.full(8, 35)]
        self.joint_weights = np.r_[np.full(12, 0.12), np.full(3, 0.55), np.full(8, 0.25)]
        self.mass = np.empty((model.nv, model.nv))
        self.previous_com_jacobian = None
        self.stride = round(SOLVE_PERIOD / model.opt.timestep)
        if self.stride < 1 or not np.isclose(self.stride * model.opt.timestep, SOLVE_PERIOD):
            raise ValueError('The braking solve period must span a whole number of physics steps.')
        self.tick = 0

    def plan_step(self):
        """Project the capture point through single support and choose a reachable landing."""
        robot, data = self.robot, self.data
        jacobian = np.zeros((3, self.model.nv))
        mujoco.mj_jacSubtreeCom(self.model, data, jacobian, robot.pelvis)
        omega = np.sqrt(9.81 / self.com_target[2])
        capture = self.com_target[:2] + (jacobian @ data.qvel)[:2] / omega
        points = np.vstack([center[:2] + SUPPORT @ rot[:2, :2].T
                            for center, rot in zip(self.foot_targets, self.foot_rotations)])
        heights = data.geom_xpos[self.soles, 2]
        if support_margin(points, capture) > 0.005 and np.max(heights) < 0.025:
            return None

        heading = self.heading[:2, :2]
        lateral_momentum = (heading.T @ (capture - self.com_target[:2]))[1]
        candidates = []
        for index, side in enumerate((1, -1)):
            stance = self.foot_targets[1-index, :2]
            sole_axes = self.foot_rotations[1-index][:2, :2]
            center_of_pressure = stance + sole_axes @ np.clip(sole_axes.T @ (capture - stance),
                                                                [-0.095, -0.035], [0.065, 0.035])
            predicted = center_of_pressure + np.exp(omega * STEP_TIME) * (capture - center_of_pressure)
            forward, lateral = heading.T @ (predicted - stance)
            target = stance + heading @ [np.clip(1.9 * forward + 0.040, -0.36, 0.36),
                                         side * np.clip(side * lateral * 1.5, 0.14, 0.36)]
            footprint = np.array([[-0.09, -0.035], [0.065, -0.035], [-0.09, 0.035], [0.065, 0.035]])
            support = np.vstack([center + footprint @ heading.T for center in (stance, target)])
            cost = np.linalg.norm(target - self.foot_targets[index, :2])
            cost += 20 * max(0, 0.03 - support_margin(support, predicted))
            if abs(lateral_momentum) > 0.04 and side * lateral_momentum < 0:
                cost += 3  # Prefer an outward foothold when falling sideways.
            if heights[index] > 0.025:
                cost -= 1  # Prefer the foot already in swing.
            candidates.append((cost, index, target))
        _, index, target = min(candidates, key=lambda choice: choice[0])
        return index, data.geom_xpos[self.soles[index]].copy(), np.r_[target, 0.008]

    def foot_reference(self, index, elapsed):
        if self.swing is None or self.swing[0] != index:
            return self.foot_targets[index], np.zeros(3), np.zeros(3)
        _, start, end = self.swing
        u = np.clip(elapsed / STEP_TIME, 0, 1)
        delta = end - start
        position = start + (10*u**3 - 15*u**4 + 6*u**5) * delta
        velocity = (30*u**2 - 60*u**3 + 30*u**4) * delta / STEP_TIME
        acceleration = (60*u - 180*u**2 + 120*u**3) * delta / STEP_TIME**2
        if u < 1:
            angle = np.pi * u
            position[2] += 0.024 * np.sin(angle)**2
            velocity[2] += 0.024 * np.pi * np.sin(2 * angle) / STEP_TIME
            acceleration[2] += 0.048 * np.pi**2 * np.cos(2 * angle) / STEP_TIME**2
        return position, velocity, acceleration

    def body_jacobian(self, point, body):
        jac = np.empty((6, self.model.nv))
        derivative = np.empty_like(jac)
        mujoco.mj_jac(self.model, self.data, jac[:3], jac[3:], point, body)
        mujoco.mj_jacDot(self.model, self.data, derivative[:3], derivative[3:], point, body)
        return jac[:, self.dofs], jac @ self.data.qvel, derivative @ self.data.qvel

    def motion_tasks(self, elapsed):
        robot, model, data = self.robot, self.model, self.data
        jacobians, targets = [], []

        def add(jac, desired, weight):
            jacobians.append(np.asarray(weight)[:, None] * jac)
            targets.append(weight * desired)

        jac, speed, bias = self.body_jacobian(data.xpos[robot.pelvis], robot.pelvis)
        rotation = data.xmat[robot.pelvis].reshape(3, 3)
        angle_error = Rotation.from_matrix(self.heading @ rotation.T).as_rotvec()
        linear = [95, 95, 125] * (self.pelvis_target - data.qpos[:3]) - [22, 22, 23] * speed[:3]
        add(jac, np.r_[linear, 95 * angle_error - 18 * speed[3:]] - bias, [8, 8, 2, 1.4, 1.4, 1.1])

        com_jac = np.zeros((3, model.nv))
        mujoco.mj_jacSubtreeCom(model, data, com_jac, robot.pelvis)
        bias = np.zeros(3)
        if self.previous_com_jacobian is not None:
            bias = (com_jac - self.previous_com_jacobian) @ data.qvel / SOLVE_PERIOD
        self.previous_com_jacobian = com_jac
        error = self.com_target - data.subtree_com[robot.pelvis]
        add(com_jac[:, self.dofs], [36, 36, 65] * error - [12, 12, 14] * (com_jac @ data.qvel) - bias,
            [5, 5, 1.5])

        for index, geom in enumerate(self.soles):
            center = data.geom_xpos[geom]
            jac, speed, bias = self.body_jacobian(center, self.foot_bodies[index])
            position, velocity, acceleration = self.foot_reference(index, elapsed)
            rotation = data.geom_xmat[geom].reshape(3, 3)
            angle_error = Rotation.from_matrix(self.foot_rotations[index] @ rotation.T).as_rotvec()
            linear = acceleration + [260, 260, 500] * (position - center) + [32, 32, 34] * (velocity - speed[:3])
            add(jac, np.r_[linear, 180 * angle_error - 24 * speed[3:]] - bias, [3, 3, 5, 0.65, 0.65, 0.6])

        count = len(robot.act)
        joint_jac = np.c_[np.zeros((count, 6)), np.eye(count)]
        posture = self.joint_kp * (self.joint_hold - data.qpos[robot.pos])
        add(joint_jac, posture - 2 * np.sqrt(self.joint_kp) * data.qvel[robot.vel], self.joint_weights)
        return np.vstack(jacobians), np.concatenate(targets)

    def torques(self):
        """Fit the tasks subject to floating-base dynamics, unilateral contact and motor limits."""
        robot, model, data = self.robot, self.model, self.data
        elapsed = data.time - self.start_time
        contacts, normal_limits = [], []
        for index, geom in enumerate(self.soles):
            rotation = data.geom_xmat[geom].reshape(3, 3)
            airborne = self.swing is not None and self.swing[0] == index and elapsed < 0.75 * STEP_TIME
            for corner in CORNERS:
                point = data.geom_xpos[geom] + rotation @ (corner * model.geom_size[geom])
                jac = np.zeros((3, model.nv))
                mujoco.mj_jac(model, data, jac, None, point, self.foot_bodies[index])
                contacts.append(jac[:, self.dofs])
                normal_limits.append(750.0 if point[2] < 0.006 and not airborne else 0.0)
        mujoco.mj_fullM(model, self.mass, data.qM)
        dynamics = np.column_stack([self.mass[np.ix_(self.dofs, self.dofs)], -np.vstack(contacts).T])
        bias = (data.qfrc_bias - data.qfrc_passive)[self.dofs]
        limits = model.actuator_ctrlrange[robot.act]
        tasks, desired = self.motion_tasks(elapsed)
        forces = 3 * len(contacts)
        hessian = sparse.block_diag((sparse.csc_matrix(np.triu(tasks.T @ tasks)), 1e-5 * sparse.eye(forces)), format='csc')
        linear = np.r_[-tasks.T @ desired, np.zeros(forces)]

        friction = [[0, 0, 1], [1, 0, -0.75], [-1, 0, -0.75], [0, 1, -0.75], [0, -1, -0.75]]
        cone = np.kron(np.eye(len(contacts)), friction)
        inequalities = np.c_[np.zeros((len(cone), len(self.dofs))), cone]
        lower = np.r_[-bias[:6], limits[:, 0] - bias[6:], np.tile([0, -np.inf, -np.inf, -np.inf, -np.inf], len(contacts))]
        upper = np.r_[-bias[:6], limits[:, 1] - bias[6:], np.c_[normal_limits, np.zeros((len(contacts), 4))].ravel()]
        qp = osqp.OSQP()
        qp.setup(P=hessian, q=linear, A=sparse.csc_matrix(np.vstack([dynamics, inequalities])), l=lower, u=upper,
                 verbose=False, eps_abs=0.01, eps_rel=0.002, max_iter=4000, polishing=False)
        result = qp.solve(raise_error=False)
        if result.info.status not in ('solved', 'solved inaccurate') or not np.isfinite(result.x).all():
            raise RuntimeError(f'Braking inverse dynamics failed at {data.time:.3f} s: {result.info.status}')
        return np.clip((dynamics @ result.x + bias)[6:], limits[:, 0], limits[:, 1])

    def apply(self):
        # MuJoCo owns the base and all actual contact forces. Only write motor controls.
        if self.tick % self.stride == 0:
            self.data.ctrl[self.robot.act] = self.torques()
        self.tick += 1
