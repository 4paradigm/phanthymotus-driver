"""Position IK for the midpoint of the two PiPER finger origins, in base mm."""
import math

import numpy as np

from . import arm

PERIOD = .05
SAMPLES = 200
MAX_STEP_DEG = 1.0
MAX_TILT_DEG = 12.0


def offsets():
    """Arc-length sampling with 0.75 s quintic speed ramps at both ends."""
    angle = np.linspace(0, math.tau, 4097)
    length = np.r_[0., np.cumsum(np.hypot(np.diff(50*np.sin(2*angle)), np.diff(75*np.sin(angle))))]
    u = np.arange(SAMPLES + 1) / SAMPLES
    ramp = np.minimum(1., np.minimum(u, 1-u) * SAMPLES * PERIOD / .75)
    speed = ramp**3 * (10 - 15*ramp + 6*ramp**2)
    distance = np.cumsum(speed[:-1] + speed[1:])
    phase = np.interp(distance / distance[-1], length / length[-1], angle)
    return np.column_stack((50*np.sin(2*phase), np.zeros_like(phase), 75*np.sin(phase)))


def tip_mm(joints_deg):
    return arm.tip(arm.fk(np.radians(joints_deg))[-1])


def max_delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


def plan(joints_deg, bounds_deg, check=lambda: None):
    """Solve the whole path before streaming. Never clip a joint or skip a knot."""
    initial = np.radians(joints_deg)
    q = initial.copy()
    frame = arm.fk(q)[-1]
    center = np.array(arm.tip(frame))
    start_rotation = np.array(frame[1])
    bounds = np.radians(bounds_deg)
    low = np.maximum(bounds[:, 0], [v[0] for v in arm.LIMITS])
    high = np.minimum(bounds[:, 1], [v[1] for v in arm.LIMITS])
    previous = joints_deg
    commands = []
    for i, offset in enumerate(offsets(), 1):
        check()
        goal = center + offset
        # Solve XYZ with J1-J3, leaving J4-J6 at their measured angles.
        # Damped least squares with a 2 mm/rad damping scale, seeded by the last knot.
        for _ in range(8):
            frames = arm.fk(q)
            p = arm.tip(frames[-1])
            error = goal - p
            if np.linalg.norm(error) < .001:
                break
            jac = np.array([arm.cross(r[2], arm.sub(p, origin))
                            for origin, r in frames[1:4]]).T
            dq = np.linalg.solve(jac.T @ jac + 4*np.eye(3), jac.T @ error)
            if np.max(np.abs(dq)) > .05:
                raise ValueError(f'ik_discontinuity at {i}')
            q[:3] += dq

        # Validate the actual SDK resolution, including both returns to the crossing.
        if i in (SAMPLES // 2, SAMPLES):
            q = initial.copy()
        command = tuple(round(math.degrees(v), 3) for v in q)
        actual = np.radians(command)
        if not np.all((low <= actual) & (actual <= high)):
            raise ValueError(f'joint_limit at {i}')
        if any(abs(a-b) > min(MAX_STEP_DEG, math.degrees(limit[2])*PERIOD)
               for a, b, limit in zip(command, previous, arm.LIMITS, strict=True)):
            raise ValueError(f'joint_step at {i}')
        frame = arm.fk(actual)[-1]
        if math.dist(arm.tip(frame), goal) > .03:
            raise ValueError(f'ik_residual at {i}')
        cosine = (np.sum(start_rotation * frame[1]) - 1) / 2
        if cosine < math.cos(math.radians(MAX_TILT_DEG)):
            raise ValueError(f'tool_tilt at {i}')
        commands.append(command)
        previous = command
    return commands
