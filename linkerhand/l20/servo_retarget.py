"""Servo-only model retargeting and bounded angle-space motion.

Uses AnyTeleop-style kinematic residuals and temporal regularization, a
constant-velocity Kalman estimator with bounded prediction, and constrained
trajectory projection. This is not a reproduction of trained DexH2R, DiffOG,
or DeltaDorsal networks. Input remains (pixel x, pixel y, confidence).
"""
import copy
import math
import time

import numpy as np

from retarget import ACTIVE, FINGERS, Retargeter, distance, visible
from task_space import HandKinematics


def finite_setting(config, name, default, lower, upper):
    value = float(config.get(name, default))
    if not math.isfinite(value) or not lower <= value <= upper:
        raise ValueError(f"servo.{name} must be in {lower}..{upper}")
    return value


class CoupledModel(HandKinematics):
    """Sixteen motor coordinates; IP/DIP use their own nonlinear tables."""

    def __init__(self, side, calibration, tip_points=None):
        super().__init__(side, calibration)
        self.names = {entry['motor_index']: name
                      for name, entry in calibration.joints.items()
                      if name not in ('thumb_ip', 'index_dip', 'middle_dip',
                                      'ring_dip', 'pinky_dip')}
        self.chains = {}
        for finger in FINGERS:
            chain = []
            for name, parent, child, origin, axis, _, _ in self.edges:
                if not name.startswith(finger + '_'):
                    continue
                x, y, z = axis
                skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                sine, cosine = np.zeros((4, 4)), np.zeros((4, 4))
                sine[:3, :3], cosine[:3, :3] = skew, skew @ skew
                # Rodrigues terms premultiplied by the fixed URDF transform.
                chain.append((name, calibration.joints[name]['motor_index'],
                              origin, origin @ sine, origin @ cosine))
            self.chains[finger] = chain
        self.allowed = {}
        for motor in ACTIVE:
            joints = [edge for edge in self.edges
                      if calibration.joints[edge[0]]['motor_index'] == motor]
            valid = [u for u in range(256) if all(
                lo <= calibration.angle(name, u) <= hi
                for name, _, _, _, _, lo, hi in joints)]
            if not valid:
                raise ValueError(f'no valid calibrated interval for motor {motor}')
            self.allowed[motor] = np.asarray(valid, dtype=float)
        for finger, point in (tip_points or {}).items():
            if finger not in FINGERS or len(point) != 3 or not all(
                    math.isfinite(float(x)) and abs(float(x)) <= .1 for x in point):
                raise ValueError('tip_points_m must contain local finite XYZ in metres')
            self.tip_points[finger] = np.asarray([*map(float, point), 1.0])

    def angle_at(self, name, command):
        u = max(0., min(255., float(command)))
        lo, hi = int(u), min(255, int(u) + 1)
        table = self.calibration.joints[name]['angle_rad']
        return table[lo] + (u - lo) * (table[hi] - table[lo])

    def project(self, commands):
        result = list(commands)
        for motor, allowed in self.allowed.items():
            result[motor] = int(allowed[np.argmin(abs(allowed - commands[motor]))])
        result[11:15] = [0] * 4
        return result

    def forward(self, commands):
        return {finger: self.tip(commands, finger) for finger in FINGERS}

    def tip(self, commands, finger):
        frame = np.eye(4)
        for name, motor, origin, sine, cosine in self.chains[finger]:
            angle = self.angle_at(name, commands[motor])
            frame = frame @ (origin + math.sin(angle) * sine +
                             (1 - math.cos(angle)) * cosine)
        return (frame @ self.tip_points[finger])[:3]

    def pose_points(self, commands, finger=None):
        result = {}
        fingers = (finger,) if finger is not None else FINGERS
        for finger in fingers:
            frame = np.eye(4)
            points = []
            for name, motor, origin, sine, cosine in self.chains[finger]:
                angle = self.angle_at(name, commands[motor])
                frame = frame @ (origin + math.sin(angle) * sine +
                                 (1 - math.cos(angle)) * cosine)
                points.append(frame[:3, 3].copy())
            points.append((frame @ self.tip_points[finger])[:3])
            result[finger] = points
        return result

    def solve_directions(self, reference, finger, variables, indices,
                         target_dirs, iterations=10, flip_y=False):
        """Somehand-style bone-direction objective on one URDF finger chain."""
        x = np.asarray(reference, dtype=float)
        anchor = x.copy()

        def project_continuous(values):
            out = values.copy()
            for motor in variables:
                allowed = self.allowed[motor]
                out[motor] = np.clip(out[motor], allowed[0], allowed[-1])
            return out

        def unit(v):
            n = float(np.linalg.norm(v))
            return v / n if n > 1e-9 else v

        def residual(values):
            pts = self.pose_points(values, finger)[finger]
            robot = []
            for i in range(3):
                a = pts[indices[i]][[1, 2]].copy()
                b = pts[indices[i + 1]][[1, 2]].copy()
                if flip_y:
                    a[0] = -a[0]; b[0] = -b[0]
                robot.append(unit(b - a))
            loss = sum(1.0 - float(np.dot(robot[i], target_dirs[i])) for i in range(3))
            prior = .00001 * sum(
                (values[motor] - anchor[motor]) ** 2 for motor in variables)
            return np.asarray([loss + prior])

        x = project_continuous(x)
        for _ in range(iterations):
            r = residual(x)
            jac = np.empty(len(variables))
            for j, motor in enumerate(variables):
                plus, minus = x.copy(), x.copy()
                plus[motor] += 1
                minus[motor] -= 1
                jac[j] = (residual(plus)[0] - residual(minus)[0]) / 2
            step = -float(r[0]) / (float(jac @ jac) + 1e-9) * jac
            step = np.clip(step, -24, 24)
            best, best_score = x, float(r @ r)
            for scale in (1., .5, .25):
                trial = x.copy()
                trial[list(variables)] += scale * step
                trial = project_continuous(trial)
                score = float(residual(trial)[0] ** 2)
                if score < best_score:
                    best, best_score = trial, score
            if np.array_equal(best, x):
                break
            x = best
        return self.project(x)

    def solve_thumb(self, reference, target_dirs, iterations=10, flip_y=False):
        return self.solve_directions(
            reference, 'thumb', (0, 5, 10, 15), (2, 3, 4, 5),
            target_dirs, iterations=iterations, flip_y=flip_y)

    def fit_pair(self, reference, finger, gap, previous=None, iterations=12):
        """Damped least squares with line search and table/URDF constraints.

        A local seven-motor solve preserves the other three fingers exactly.
        A nonzero model-space gap is not a calibrated physical contact point.
        """
        index = FINGERS[1:].index(finger)
        variables = (0, 5, 10, 15, index + 1, index + 6, index + 16)
        reference = self.project(reference)
        x = np.asarray(reference, dtype=float)
        if previous is not None:
            x[list(variables)] = np.asarray(previous)[list(variables)]
        anchor = np.asarray(reference, dtype=float)

        def project_continuous(values):
            out = values.copy()
            for motor in variables:
                out[motor] = np.clip(out[motor], self.allowed[motor][0],
                                     self.allowed[motor][-1])
            return out

        x = project_continuous(x)

        def residual(values):
            delta = self.tip(values, 'thumb') - self.tip(values, finger)
            length = float(np.linalg.norm(delta))
            radial = delta * (length - gap) / max(length, 1e-9)
            return np.r_[radial, .00001 * (values[list(variables)] - anchor[list(variables)])]

        before = float(np.linalg.norm(self.tip(reference, 'thumb') -
                                      self.tip(reference, finger)))
        count = 0
        for count in range(iterations):
            r = residual(x)
            if float(np.linalg.norm(r[:3])) < .001:
                break
            jac = []
            for motor in variables:
                plus, minus = x.copy(), x.copy()
                plus[motor] += 1
                minus[motor] -= 1
                jac.append((residual(plus) - residual(minus)) / 2)
            jac = np.column_stack(jac)
            step = -np.linalg.solve(jac.T @ jac + np.eye(7) * 1e-8, jac.T @ r)
            step = np.clip(step, -24, 24)
            best, score = x, float(r @ r)
            for scale in (1., .5, .25):
                trial = x.copy()
                trial[list(variables)] += scale * step
                trial = project_continuous(trial)
                value = residual(trial)
                if float(value @ value) < score:
                    best, score = trial, float(value @ value)
            if np.array_equal(best, x):
                break
            x = best
        commands = list(reference)
        projected = self.project(x)
        for motor in variables:
            commands[motor] = projected[motor]
        after = float(np.linalg.norm(self.tip(commands, 'thumb') - self.tip(commands, finger)))
        return commands, {
            'finger': finger, 'desired_gap_mm': gap * 1000,
            'before_gap_mm': before * 1000, 'after_gap_mm': after * 1000,
            'gap_source': 'proposed_ik_target_before_filter_and_motion_limits',
            'converged': abs(after - gap) < .003, 'iterations': count + 1,
            'collision_checked': False, 'physical_contact_calibrated': False,
        }


class JointEstimator:
    """Angle/velocity Kalman filter followed by EWMA and bounded prediction."""

    def __init__(self, config):
        self.noise = finite_setting(config, 'measurement_noise_rad', .045, .001, .5)
        self.process = finite_setting(config, 'process_acceleration_rad_s2', 5., .1, 100.)
        self.tau = finite_setting(config, 'smoothing_s', .08, .01, 1.)
        self.horizon = finite_setting(config, 'prediction_s', .02, 0., .10)
        self.max_velocity = finite_setting(config, 'max_velocity_rad_s', 2., .05, 10.)
        self.prediction_velocity_deadband = finite_setting(
            config, 'prediction_velocity_deadband_rad_s', .08, 0., 1.)

    def update(self, state, observation, now, confidence=1.):
        if not state or now - state['time'] > .6:
            state.update(angle=observation, velocity=0., smooth=observation,
                         covariance=[[.01, 0.], [0., .1]], time=now)
            return observation
        dt = max(.001, min(.2, now - state['time']))
        f = np.array([[1., dt], [0., 1.]])
        x = f @ np.array([state['angle'], state['velocity']])
        p = f @ np.asarray(state['covariance']) @ f.T
        p += self.process**2 * np.array([[dt**4/4, dt**3/2], [dt**3/2, dt**2]])
        variance = (self.noise / max(.3, confidence))**2
        gain = p[:, 0] / (p[0, 0] + variance)
        innovation = np.clip(observation - x[0], -.7, .7)
        x += gain * innovation
        # Joseph form avoids negative covariance through numerical drift.
        correction = np.eye(2) - np.outer(gain, [1., 0.])
        p = correction @ p @ correction.T + np.outer(gain, gain) * variance
        x[1] = np.clip(x[1], -self.max_velocity, self.max_velocity)
        alpha = 1 - math.exp(-dt / self.tau)
        smooth = state['smooth'] + alpha * (float(x[0]) - state['smooth'])
        # Do not extrapolate a nearly stationary joint: prediction lead was
        # visible as a small oscillation after the hand had reached target.
        prediction = smooth
        if abs(float(x[1])) > self.prediction_velocity_deadband:
            prediction += float(x[1]) * self.horizon
        state.update(angle=float(x[0]), velocity=float(x[1]), smooth=smooth,
                     covariance=p.tolist(), time=now)
        return prediction


class ServoRetargeter:
    """Continuous dorsal-view mapping; no discrete gesture-preset takeover."""

    def __init__(self, global_config):
        config = global_config['plugins']['servo']
        base = copy.deepcopy(global_config)
        base['plugins']['servo']['smoothing_s'] = .02
        self.base = Retargeter(base)
        # Keep only the explicit thumbs-up anchor. Other digits stay continuous
        # and must not replace a live pose with a stored number preset.
        for side in self.base.anchors:
            self.base.anchors[side] = {
                name: pose for name, pose in self.base.anchors[side].items()
                if name == 'thumb_up_gesture'}
        self.models = {side: CoupledModel(side, calibration, config.get('tip_points_m'))
                       for side, calibration in self.base.calibrations.items()}
        self.estimator = JointEstimator(config)
        self.gap = finite_setting(config, 'pinch_gap_m', .008, .004, .04)
        self.iterations = int(finite_setting(config, 'ik_iterations', 12, 1, 60))
        self.interval = 1 / finite_setting(config, 'ik_hz', 10, 1, 20)
        self.static_yaw = int(finite_setting(config, 'static_yaw', 127, 0, 255))
        self.distal_from_mcp = bool(config.get('distal_from_mcp', True))
        self.fist_assist = bool(config.get('fist_assist', True))
        self.vector_thumb = bool(config.get('vector_thumb', True))
        self.vector_fingers = bool(config.get('vector_fingers', True))
        self.vector_iterations = int(finite_setting(
            config, 'vector_iterations', 6, 1, 20))
        self.thumb_spread_gain = finite_setting(config, 'thumb_spread_gain', 1., 0., 2.)
        self.deadband = math.radians(finite_setting(
            config, 'angle_deadband_deg', 2., 0., 45.))
        self.open_poses = {side: list(config[f'{side}_open_pose'])
                           for side in self.models}
        self.fist_poses = {side: list(config[f'{side}_fist_pose'])
                          for side in self.models}

    @staticmethod
    def has_observation(points):
        from retarget import partial_angles
        try:
            return any(a is not None for values in partial_angles(points).values() for a in values)
        except (ValueError, TypeError):
            return False

    @staticmethod
    def pair_intent(points, state, now):
        if not visible(points, (4, 5, 17)):
            state.clear()
            return None
        width = distance(points[5], points[17])
        if width < 8:
            state.clear()
            return None
        pairs = sorted((distance(points[4], points[tip]) / width, finger)
                       for finger, tip in zip(FINGERS[1:], (8, 12, 16, 20))
                       if visible(points, (tip,)))
        if not pairs or (len(pairs) > 1 and pairs[1][0] - pairs[0][0] < .04):
            state.clear()
            return None
        ratio, finger = pairs[0]
        if finger == state.get('selected') and ratio < .55:
            return finger, ratio
        if ratio > .40:
            state.clear()
            return None
        if finger != state.get('candidate'):
            state.clear()
            state.update(candidate=finger, since=now, frames=1)
        else:
            state['frames'] += 1
        if state['frames'] >= 3 and now - state['since'] >= .12:
            state['selected'] = finger
            return finger, ratio
        return None

    def map(self, points, side, state, now, reference, source_time=None):
        started = time.perf_counter()
        model = self.models[side]
        raw_state = state.setdefault('projection', {})
        target = self.base.map(points, side, raw_state, now, reference)
        observed = set(raw_state['observed_indices'])
        # Somehand-style vector direction solve: use the L20 URDF chains
        # against projected human bone directions.
        if raw_state.get('gesture') != 'thumb_up_gesture':
            lateral = np.asarray(points[17][:2], dtype=float) - points[5][:2]
            forward = np.asarray(points[9][:2], dtype=float) - points[0][:2]
            width = float(np.linalg.norm(lateral))
            if width >= 8:
                lateral /= width
                forward -= lateral * np.dot(forward, lateral)
                length = float(np.linalg.norm(forward))
                if length >= .15 * width:
                    forward /= length
                    origin = np.asarray(points[0][:2], dtype=float)

                    def human_dirs(indices):
                        pts = []
                        for index in indices:
                            delta = np.asarray(points[index][:2], dtype=float) - origin
                            pts.append(np.asarray([
                                float(np.dot(delta, lateral)),
                                float(np.dot(delta, forward))]))
                        dirs = []
                        for a, b in zip(pts, pts[1:]):
                            n = float(np.linalg.norm(b - a))
                            dirs.append((b - a) / n if n > 1e-9 else np.zeros(2))
                        return dirs

                    if self.vector_thumb and visible(points, (1, 2, 3, 4)):
                        dirs = human_dirs((1, 2, 3, 4))
                        if all(np.linalg.norm(d) > .5 for d in dirs):
                            target = model.solve_thumb(target, dirs, iterations=self.vector_iterations, flip_y=True)
                            observed.update((0, 5, 10, 15))
                    if self.vector_fingers:
                        for finger, base in zip(FINGERS[1:], (5, 9, 13, 17)):
                            indices = (base, base + 1, base + 2, base + 3)
                            if not visible(points, indices):
                                continue
                            dirs = human_dirs(indices)
                            if not all(np.linalg.norm(d) > .5 for d in dirs):
                                continue
                            offset = FINGERS.index(finger) - 1
                            variables = (1 + offset, 6 + offset, 16 + offset)
                            target = model.solve_directions(
                                target, finger, variables, (1, 2, 3, 4),
                                dirs, iterations=self.vector_iterations, flip_y=True)
                            observed.update(variables)
        # Without the per-finger vector path, keep the four fingers vertical.
        if not self.vector_fingers:
            for motor in (6, 7, 8, 9):
                target[motor] = self.static_yaw
                observed.add(motor)
        # The four fingers stay vertical: lateral splay is intentionally not
        # mapped. Command 127 is the zero-angle centre of the roll table.
        for motor in (6, 7, 8, 9):
            target[motor] = self.static_yaw
            observed.add(motor)
        # A dorsal camera often loses PIP/DIP when the human makes a fist.
        # If the MCP is observed, use its calibrated curl fraction to drive the
        # coupled tip motor instead of leaving the finger extended.
        if self.distal_from_mcp:
            for index, finger in enumerate(FINGERS[1:]):
                tip_motor, base_motor = 16 + index, 1 + index
                if tip_motor in observed or base_motor not in observed:
                    continue
                open_base = model.calibration.angle(
                    f'{finger}_mcp_pitch', self.open_poses[side][base_motor])
                fist_base = model.calibration.angle(
                    f'{finger}_mcp_pitch', self.fist_poses[side][base_motor])
                span = open_base - fist_base
                if abs(span) < 1e-6:
                    continue
                current = model.calibration.angle(
                    f'{finger}_mcp_pitch', target[base_motor])
                fraction = max(0., min(1., (open_base - current) / span))
                if fraction < .05:
                    continue
                target[tip_motor] = round(
                    self.open_poses[side][tip_motor] +
                    fraction * (self.fist_poses[side][tip_motor] -
                                self.open_poses[side][tip_motor]))
                observed.add(tip_motor)
        # Thumb spread is a continuous outward cue. Opposition (pinch) still
        # wins; without it, drive yaw/roll toward the configured thumbs-up
        # thumb pose so the thumb flips outward instead of lying across palm.
        axes = raw_state.get('thumb_axes') or {}
        spread = axes.get('spread')
        opposition = axes.get('opposition')
        if (raw_state.get('gesture') != 'thumb_up_gesture' and
                spread is not None and (opposition is None or opposition < .35)):
            anchor = self.base.anchors[side].get('thumb_up_gesture')
            if anchor is not None:
                weight = max(0., min(1., float(spread) * self.thumb_spread_gain))
                for motor, name in ((5, 'thumb_cmc_roll'), (10, 'thumb_cmc_yaw')):
                    start = model.calibration.angle(name, self.open_poses[side][motor])
                    goal = model.calibration.angle(name, anchor[motor])
                    target[motor] = model.calibration.inverse(
                        name, start + weight * (goal - start))
                    observed.add(motor)
        fist_assist = False
        if self.fist_assist:
            fractions = []
            for index, finger in enumerate(FINGERS[1:]):
                base_motor = 1 + index
                open_base = model.calibration.angle(
                    f'{finger}_mcp_pitch', self.open_poses[side][base_motor])
                fist_base = model.calibration.angle(
                    f'{finger}_mcp_pitch', self.fist_poses[side][base_motor])
                span = open_base - fist_base
                if abs(span) < 1e-6:
                    fractions.append(0.)
                    continue
                current = model.calibration.angle(
                    f'{finger}_mcp_pitch', target[base_motor])
                fractions.append(max(0., min(1., (open_base - current) / span)))
            if len(fractions) == 4 and min(fractions) >= .5:
                # A dorsal fist often loses one fingertip and leaves the hand
                # stuck half closed. Once all four MCPs are curling, finish the
                # configured fist instead of trusting the missing fingertip.
                for index in range(4):
                    target[1 + index] = self.fist_poses[side][1 + index]
                    target[16 + index] = self.fist_poses[side][16 + index]
                    observed.update((1 + index, 16 + index))
                fist_assist = True
        intent = self.pair_intent(points, state.setdefault('intent', {}), now)
        task = {'finger': None, 'collision_checked': False,
                'physical_contact_calibrated': False, 'fist_assist': fist_assist}
        if intent is not None:
            finger, ratio = intent
            index = FINGERS.index(finger)
            required = {0, 5, 10, 15, index, index + 5, index + 15}
            # A hidden phalanx is held, never reconstructed as a confident
            # joint solely because two projected fingertips overlap.
            if required.issubset(observed):
                gap = self.gap + .07 * min(1., max(0., (ratio - .04) / .36))
                previous = state.get('ik')
                if (previous is None or previous['finger'] != finger or
                        now - previous['time'] >= self.interval):
                    solution, task = model.fit_pair(target, finger, gap,
                        previous['commands'] if previous and previous['finger'] == finger else None,
                        self.iterations)
                    state['ik'] = {'finger': finger, 'time': now,
                                   'commands': solution, 'status': task}
                else:
                    solution, task = previous['commands'], dict(previous['status'])
                    task['reused'] = True
                for motor in required:
                    target[motor] = solution[motor]
        else:
            state.pop('ik', None)
        target = model.project(target)
        filters = state.setdefault('filters', {})
        output = list(state.get('filtered', reference))
        scores = [max(0., min(1., float(p[2]))) for p in points
                  if math.isfinite(float(p[2]))]
        confidence = sum(scores) / max(1, len(scores))
        for motor in observed:
            name = model.names[motor]
            estimate = self.estimator.update(filters.setdefault(str(motor), {}),
                model.calibration.angle(name, target[motor]),
                now if source_time is None else source_time, confidence)
            output[motor] = model.calibration.inverse(name, estimate)
        output = model.project(output)
        previous = state.get('filtered')
        if previous is not None and raw_state.get('gesture') is None:
            for motor in observed:
                name = model.names[motor]
                if abs(model.calibration.angle(name, output[motor]) -
                       model.calibration.angle(name, previous[motor])) < self.deadband:
                    output[motor] = previous[motor]
        state.update(filtered=output, observed_indices=sorted(observed),
                     held_indices=sorted(set(ACTIVE) - observed),
                     partial_observation=raw_state['partial_observation'],
                     gesture=None, mapping_mode='coupled_kinematic',
                     task_space=task, input_geometry='2d_pixels_confidence',
                     prediction_s=self.estimator.horizon,
                     solve_ms=(time.perf_counter() - started) * 1000)
        return output


class AngleTrajectory:
    """Servo-only angle-space velocity/acceleration and raw-step limits.

    Float integration carries sub-command motion across ticks. Physical output
    is quantized by the 8-bit tables. State is committed only after CAN writes.
    """

    def __init__(self, mapper, config):
        self.models = mapper.models
        self.velocity = finite_setting(config, 'max_velocity_rad_s', 1.5, .05, 10.)
        self.acceleration = finite_setting(config, 'max_acceleration_rad_s2', 6., .1, 100.)
        self.max_step = int(config.get('max_step', 12))
        self.deadband = math.radians(finite_setting(
            config, 'angle_deadband_deg', 2., 0., 45.))
        self.settle_velocity = finite_setting(
            config, 'settle_velocity_rad_s', .08, 0., .5)

    def propose(self, side, current, target, state, now):
        model = self.models[side]
        dt = max(.001, min(.1, now - state.get('time', now - .05)))
        old = state.get('joints', {})
        joints = {}
        result = list(current)
        for motor in ACTIVE:
            name = model.names[motor]
            measured = model.calibration.angle(name, current[motor])
            position, velocity = old.get(str(motor), [measured, 0.])
            # Reset a stale predictor or external displacement to feedback.
            if now - state.get('time', now) > .6 or abs(position - measured) > .25:
                position, velocity = measured, 0.
            goal = model.calibration.angle(name, target[motor])
            error = goal - position
            if abs(error) <= self.deadband and abs(velocity) <= self.settle_velocity:
                # Reached: hold measured command instead of chasing residual
                # sensor/quantization noise forever.
                result[motor] = current[motor]
                joints[str(motor)] = [measured, 0.]
                continue
            wanted = math.copysign(min(self.velocity,
                math.sqrt(2 * self.acceleration * abs(error)), abs(error) / dt), error)
            delta = max(-self.acceleration * dt, min(self.acceleration * dt, wanted - velocity))
            velocity += delta
            position += velocity * dt
            # Intersect all active/passive table limits, plus the raw per-write
            # bound relative to measured positions (not a speculative command).
            allowed = [int(u) for u in model.allowed[motor]
                       if abs(u - current[motor]) <= self.max_step]
            if not allowed:
                # Existing feedback outside the model range is not repaired by
                # an unbounded motion; hold it for explicit operator recovery.
                result[motor] = current[motor]
                joints[str(motor)] = [measured, 0.]
                continue
            result[motor] = min(allowed, key=lambda u: abs(model.calibration.angle(name, u) - position))
            actual = model.calibration.angle(name, result[motor])
            if abs(actual - position) > .025:
                position = actual
            joints[str(motor)] = [position, velocity]
        result[11:15] = list(current[11:15])
        return result, {'time': now, 'joints': joints}
