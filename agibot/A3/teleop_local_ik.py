"""A3-only bounded local IK; shared ArmChain/G1 behaviour stays unchanged.

Reference: G1's IK penalizes distance from the seed during optimization, not
only after solving. Here a seed-centred trust box is a hard bound, combined
with damped steps and backtracking. Exact pose residual gates remain external.
"""
from common.control.kinematics import ArmChain


class LocalArmChain(ArmChain):
    def solve_bounded(self, target_pose, seed, *, extra, lower, upper, seed_radius):
        np, pin = self._np, self._pin
        configuration = self._configuration(seed, extra)
        target = self._placement_of(target_pose)
        seed = np.asarray(seed, dtype=float)
        lo = np.maximum(np.asarray(lower), seed-seed_radius)
        hi = np.minimum(np.asarray(upper), seed+seed_radius)
        indices = self._q_index

        def evaluate(q):
            pin.forwardKinematics(self._model, self._data, q)
            pin.updateFramePlacement(self._model, self._data, self._tip)
            pose = self._data.oMf[self._tip]
            position = target.translation-pose.translation
            rotation = pin.log3(target.rotation @ pose.rotation.T)
            # Dimensionless residual scaling keeps 1 mm and 1 mrad criteria
            # equally visible. This is not G1's five-DOF objective weighting.
            error = np.concatenate((position, rotation))
            return error, float(np.linalg.norm(position)), float(np.linalg.norm(rotation))

        error, position, rotation = evaluate(configuration)
        damping = .01
        iterations = 0
        for iterations in range(1, 51):
            if position < .001 and rotation < .001:
                break
            jacobian = pin.computeFrameJacobian(self._model, self._data, configuration,
                self._tip, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self._v_index]
            step = jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T+damping*damping*np.eye(6), error)
            # Bound the entire step, preserving its direction near singularities.
            largest = float(np.max(np.abs(step)))
            if largest > .05:
                step *= .05/largest
            cost = float(error @ error)
            accepted = False
            for factor in (1., .5, .25, .125, .0625):
                candidate = configuration.copy()
                candidate[indices] = np.clip(configuration[indices]+factor*step, lo, hi)
                trial, new_position, new_rotation = evaluate(candidate)
                if float(trial @ trial) < cost-1e-15:
                    configuration, error = candidate, trial
                    position, rotation = new_position, new_rotation
                    damping = max(.001, damping*.7)
                    accepted = True
                    break
            if not accepted:
                damping *= 3.
                # A clipped boundary or stationary point must not produce
                # increasingly aggressive steps or an unbounded retry loop.
                if damping > 1.:
                    break
                error, position, rotation = evaluate(configuration)
        error, position, rotation = evaluate(configuration)
        return tuple(float(configuration[i]) for i in indices), position, rotation, iterations
