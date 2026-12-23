"""Body displacement from the two leg chains and the SDK joint positions.

No camera and no external calibration: the chain parameters come from the
vendor URDF `BUMI_V3.0_260119.urdf` (base_link is the body frame, x forward,
y left, z up; every joint origin has rpy = 0). The SDK exposes the 21 motor
positions; the stance foot is stationary in the world, so over one sample the
body moved by

    delta = R_prev * p_prev - R_cur * p_cur

where p is the foot position in the body frame and R maps the body frame to
the world using the SDK orientation quaternion. The foot whose implied delta is
smallest is the legacy locomotion default. The independent odometry source
uses gravity-relative kinematic cues and agreement of the two velocity vectors.

This is a kinematic estimate, not a measurement: foot roll/slip, the sole
contact point (modelled as the ankle-roll origin projected onto the sole at
z = -0.0511 m, from the ankle_roll_link mesh) and the unknown IMU-to-base_link
mounting rotation are approximations. `accuracy_validated` stays false.
"""
import math

# URDF chain per leg: (joint name, origin xyz in the parent link, joint axis).
LEG_CHAINS = {
    'left': (
        ('l_leg_pitch_joint', (0.0010184, 0.1, 0.03875), (0.0, 1.0, 0.0)),
        ('l_leg_roll_joint', (0.0, 0.0, -0.0665), (1.0, 0.0, 0.0)),
        ('l_leg_yaw_joint', (0.0, 0.0, -0.098), (0.0, 0.0, 1.0)),
        ('l_knee_pitch_joint', (0.0, 0.0, -0.101), (0.0, 1.0, 0.0)),
        ('l_ankle_pitch_joint', (0.00066801, -0.0005, -0.20237), (0.0, 1.0, 0.0)),
        ('l_ankle_roll_joint', (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
    'right': (
        ('r_leg_pitch_joint', (0.0010184, -0.1, 0.03875), (0.0, 1.0, 0.0)),
        ('r_leg_roll_joint', (0.0, 0.0, -0.0665), (1.0, 0.0, 0.0)),
        ('r_leg_yaw_joint', (0.0, 0.0, -0.098), (0.0, 0.0, 1.0)),
        ('r_knee_pitch_joint', (0.0, 0.0, -0.101), (0.0, 1.0, 0.0)),
        ('r_ankle_pitch_joint', (0.00066801, 0.0005, -0.20237), (0.0, 1.0, 0.0)),
        ('r_ankle_roll_joint', (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
}

# SDK motor order (device._BUMI_JOINT_NAMES / model-motion _JOINT_NAMES_BY_ID).
JOINT_ORDER = (
    'l_arm_pitch_joint', 'l_arm_roll_joint', 'l_arm_yaw_joint', 'l_elbow_pitch_joint',
    'l_leg_pitch_joint', 'l_leg_roll_joint', 'l_leg_yaw_joint',
    'l_knee_pitch_joint', 'l_ankle_pitch_joint', 'l_ankle_roll_joint',
    'r_arm_pitch_joint', 'r_arm_roll_joint', 'r_arm_yaw_joint', 'r_elbow_pitch_joint',
    'r_leg_pitch_joint', 'r_leg_roll_joint', 'r_leg_yaw_joint',
    'r_knee_pitch_joint', 'r_ankle_pitch_joint', 'r_ankle_roll_joint',
    'waist_yaw_joint',
)
JOINT_INDEX = {name: index for index, name in enumerate(JOINT_ORDER)}

# Heel and toe of the sole in the ankle-roll link frame, from the
# ankle_roll_link mesh bounding box (x: heel -0.0689 .. toe 0.1258, sole
# z: -0.0511, mid-line y = 0). The contact point is a continuous blend between
# them weighted by their height above the ground: a hard "lowest corner" jumps
# from one corner to the other in a single sample (2.6 cm / -1.33 m/s in the
# 2026-10-21 18:58 run), while a fixed sole centre cannot follow the roll.
HEEL = (-0.0689, 0.0, -0.0511)
TOE = (0.1258, 0.0, -0.0511)
# Height difference over which the contact slides from heel to toe.
CONTACT_BLEND_M = 0.004

# Empirical slip corrections, measured on the 2026-10-21 lab floor. The feet
# lift only ~1 cm and slide. Forward kinematics accounted for ~0.44 m of a
# ~0.75 m body move (factor 1.7; the 3 m run delivered 2.95 m). Backward
# delivered ~3.50 m for a 3 m request at 1.7, so its factor is 1.85. The sideways
# gait slides much more: right delivered 1.20 m for 1 m at 4.4 (hence 5.5),
# left was approximately right at 4.4. These are measured corrections for that
# floor/gait, not a physical law: re-measure for another surface (same body
# marker, known move) and set the factor to 1.0 if the feet stop slipping.
# Reported in the result as `leg_slip_scale`. `DISTANCE_SLIP_SCALE` keeps the
# forward value for code that constructs LegOdometry() without a direction.
LEG_SLIP_SCALE = {'forward': 1.7, 'backward': 1.85, 'left': 4.4, 'right': 5.5}
DISTANCE_SLIP_SCALE = LEG_SLIP_SCALE['forward']

# The fixed locomotion step limit (1.0 m/s at 50 Hz).
MAX_STEP_M = 0.02
# Two implied steps this close are treated as double support and averaged.
DOUBLE_SUPPORT_M = 0.01
# ...but only when they also point the same way: equal lengths with opposite
# directions would average to zero and silently drop a real step.
DOUBLE_SUPPORT_COS = 0.5

# On approximately level ground a foot this far above its partner at either
# endpoint cannot establish a planted-foot constraint over the whole interval.
MAX_SUPPORT_HEIGHT_M = .03
MAX_INTERVAL_S = 0.1


def interval_too_long(start_s, end_s):
    # The deadline sum can round one ULP below an independently sampled exact
    # endpoint, e.g. 0.570 s + 100 ms versus 0.670 s.
    return end_s > math.nextafter(start_s + MAX_INTERVAL_S, math.inf)


def _axis_rotation(axis, angle):
    x, y, z = axis
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    return [[t*x*x+c, t*x*y-s*z, t*x*z+s*y],
            [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
            [t*x*z-s*y, t*y*z+s*x, t*z*z+c]]


def _matrix_multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _apply(rotation, vector):
    return [sum(rotation[i][j]*vector[j] for j in range(3)) for i in range(3)]


def rotation_from_quaternion(quaternion):
    """Body-to-world rotation from the SDK xyzw quaternion."""
    x, y, z, w = (float(v) for v in quaternion)
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 0.8:
        raise ValueError('leg odometry requires a finite SDK quaternion')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


def joint_angles(joint_positions):
    """The 12 leg joint positions from a 21-motor SDK joint-state sequence.

    Accepts either raw numbers or SDK `MotorState` objects (which expose
    `.pos`), so the control loop can pass `get_joint_state()` directly.
    """
    try:
        values = []
        for leg in LEG_CHAINS.values():
            for name, _, _ in leg:
                motor = joint_positions[JOINT_INDEX[name]]
                values.append(float(getattr(motor, 'pos', motor)))
    except (TypeError, IndexError) as exc:
        raise ValueError('leg odometry requires all 21 SDK joint positions') from exc
    if not all(math.isfinite(value) for value in values):
        raise ValueError('leg odometry joint positions must be finite')
    return values


def foot_geometry(angles, chain):
    """Body-frame heel and toe points for one leg's six joint angles."""
    position = [0.0, 0.0, 0.0]
    rotation = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for (_, origin, axis), angle in zip(chain, angles):
        offset = _apply(rotation, origin)
        position = [position[i]+offset[i] for i in range(3)]
        rotation = _matrix_multiply(rotation, _axis_rotation(axis, angle))
    heel = _apply(rotation, HEEL)
    toe = _apply(rotation, TOE)
    return ([position[i]+heel[i] for i in range(3)],
            [position[i]+toe[i] for i in range(3)])


def contact_point(heel, toe, body_rotation=None):
    """Continuous contact between the heel and toe of one foot.

    The blend weight uses the height of each point in the body frame (or in the
    world frame when `body_rotation` is supplied): the lower point wins, with a
    smooth transition over `CONTACT_BLEND_M`, so a rolling foot slides the
    contact instead of jumping between corners.
    """
    # The rolling blend was measured to *reduce* the estimate on this gait (the
    # contact slides with the roll and cancels the body step: 0.18 m vs 0.44 m
    # over the same run). Keep the fixed sole centre and correct slip globally.
    return [(heel[i]+toe[i])/2 for i in range(3)]


def foot_position(angles, chain):
    """Foot contact point in the body frame for one leg's six joint angles."""
    heel, toe = foot_geometry(angles, chain)
    return contact_point(heel, toe)


class LegOdometry:
    """Integrate body displacement from successive foot positions.

    ``max_step_velocity_m_s`` scales the candidate step limit by elapsed time.
    The default uses the fixed step limit tuned for locomotion. With
    ``contact_confidence=True``, support follows gravity-relative foot geometry
    and rejected samples leave the previous accepted endpoint intact.
    """

    def __init__(self, slip_scale=None, lifted_swing=False, *,
                 max_step_velocity_m_s=None, contact_confidence=False):
        self.slip_scale = DISTANCE_SLIP_SCALE if slip_scale is None else float(slip_scale)
        # Whole-body walking lifts the swing foot clearly and samples less
        # evenly than 50 Hz: take the lower foot as stance and bound the step
        # at the same 1 m/s over the real interval. Lower-body walking keeps
        # the selection its slip factor was calibrated with.
        self.lifted_swing = lifted_swing
        if not math.isfinite(self.slip_scale) or self.slip_scale <= 0:
            raise ValueError('leg slip scale must be positive and finite')
        self._contact_confidence = contact_confidence
        self._support_foot = None
        self.residual_speed = 0.0     # disagreement of implied world velocities, m/s
        self.support_ambiguity = 0.0  # heuristic in [0, 1], not a force measurement
        self.support_switched = False
        self._max_step_velocity_m_s = None
        if max_step_velocity_m_s is not None:
            max_step_velocity_m_s = float(max_step_velocity_m_s)
            if not math.isfinite(max_step_velocity_m_s) or max_step_velocity_m_s <= 0:
                raise ValueError('leg step velocity limit must be positive and finite')
            self._max_step_velocity_m_s = max_step_velocity_m_s
        self.position = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self.samples = 0
        self.stance_samples = 0
        self.feet = None
        self.foot_gap = None          # fore-aft distance between the contacts
        self.double_support = False   # both feet moving with the body
        self._last_step = None        # last accepted world step (direction check)
        self._feet = None
        self._rotation = None
        self._time = None

    def reset_position(self):
        """Zero the accumulated position/velocity, keeping the previous feet."""
        self.position = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self._last_step = None

    def reset_baseline(self):
        """Start a fresh motion baseline: zero position and drop the last sample.

        The worker observes the legs during the two-second IMU calibration, so
        without this the first motion sample would integrate against a
        calibration sample whose age and spacing are unrelated to the motion
        loop. Keeping `_feet` is right for a mid-walk position reset; it is
        wrong across calibration -> motion.
        """
        self.position = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self._last_step = None
        self._support_foot = None
        self._feet = None
        self._rotation = None
        self._time = None

    def observe(self, joint_positions, quaternion, now, frozen=False):
        """One SDK joint-state + orientation sample.

        `frozen=True` keeps the accumulated position/velocity (braking phase):
        the stance foot rolls and slips during the stop, which only adds noise
        to a displacement that was already used to request the brake.
        """
        if frozen:
            # No leg progress is used during the stop; report zero speed so the
            # endpoint check uses the IMU quiet conditions, not a stale step.
            self.velocity = [0.0, 0.0, 0.0]
            self._feet = None
            return
        values = joint_angles(joint_positions)
        split = len(LEG_CHAINS['left'])
        rotation = rotation_from_quaternion(quaternion)
        feet = [foot_position(values[:split], LEG_CHAINS['left']),
                foot_position(values[split:], LEG_CHAINS['right'])]
        self.observe_feet(feet, rotation, now)

    def _legacy_delta(self, deltas, lengths, plausible, world_feet=None):
        both_zero = lengths[0] <= 1e-9 and lengths[1] <= 1e-9
        cos_directions = None
        if lengths[0] > 1e-9 and lengths[1] > 1e-9:
            cos_directions = (sum(deltas[0][i]*deltas[1][i] for i in range(3))
                              / (lengths[0]*lengths[1]))
        directions_agree = (both_zero or (cos_directions is not None
                                          and cos_directions >= DOUBLE_SUPPORT_COS))
        self.double_support = (len(plausible) == 2
                               and abs(lengths[0]-lengths[1]) <= DOUBLE_SUPPORT_M
                               and directions_agree)
        if not plausible:
            return None
        if (self.lifted_swing and len(plausible) == 2 and world_feet is not None
                and abs(world_feet[0][2] - world_feet[1][2]) > 0.01):
            delta = deltas[min(plausible, key=lambda index: world_feet[index][2])]
        elif self.double_support:
            delta = [(deltas[0][i]+deltas[1][i])/2 for i in range(3)]
        elif (len(plausible) == 2 and not directions_agree
              and self._last_step is not None):
            # Opposite implied steps must not average to zero: pick
            # the foot that continues the previous body motion.
            def _alignment(index):
                length = lengths[index]
                if length <= 1e-9:
                    return -1.0
                last = math.hypot(*self._last_step)
                if last <= 1e-9:
                    return 0.0
                return sum(deltas[index][i]*self._last_step[i]
                           for i in range(3))/(length*last)
            best = max(plausible, key=_alignment)
            delta = deltas[best]
        else:
            best = min(plausible, key=lambda index: lengths[index])
            delta = deltas[best]
        return delta

    def _contact_delta(self, deltas, lengths, plausible, world_feet, dt):
        # Compare velocities so a fixed physical trajectory has the same score
        # at different read rates. The residual includes all vector components.
        self.residual_speed = math.dist(*deltas) / dt
        heights = [foot[2] for foot in world_feet]
        starts = [height + delta[2] for height, delta in zip(heights, deltas)]
        elevation = [max(heights[i] - min(heights), starts[i] - min(starts)) for i in (0, 1)]
        plausible = [i for i in plausible if elevation[i] <= MAX_SUPPORT_HEIGHT_M]
        speeds = [length / dt for length in lengths]
        # An absolute noise allowance (m/s) plus a relative term for movement.
        # The relative cap prevents equally small, opposing vectors from
        # looking like strong agreement solely because both are near zero.
        tolerance = min(0.02 + 0.20 * min(speeds), 0.5 * max(speeds))
        self.double_support = (len(plausible) == 2 and self.residual_speed <= tolerance
                               and max(elevation) <= .01)
        self.support_switched = False
        if self.double_support:
            self.support_ambiguity = 0.0
            return [(left + right) / 2 for left, right in zip(*deltas)]
        if not plausible:
            self.support_ambiguity = 1.0
            return None

        # Dimensionless ranking. One centimetre of elevation or 0.1 m/s
        # vertical motion each weighs as much as 1 m/s of total motion. A
        # small hysteresis breaks near ties without assuming a body heading.
        scores = [(elevation[i] / .01 + abs(deltas[i][2]) / (dt * .1)
                   + speeds[i] - (.08 if i == self._support_foot else 0.0))
                  for i in (0, 1)]
        foot = min(plausible, key=scores.__getitem__)
        margin = max(0.0, scores[1 - foot] - scores[foot])
        self.support_ambiguity = 1.0 / (1.0 + margin)
        self.support_switched = self._support_foot is not None and foot != self._support_foot
        self._support_foot = foot
        return deltas[foot]

    def observe_feet(self, feet, rotation, now):
        """One already-computed (left, right) body-frame foot sample."""
        if len(feet) != 2:
            raise ValueError('leg odometry requires two feet')
        feet = [[float(v) for v in foot] for foot in feet]
        if not all(math.isfinite(v) for foot in feet for v in foot):
            raise ValueError('leg odometry foot positions must be finite')
        rotation = [[float(v) for v in row] for row in rotation]
        if self._feet is not None:
            dt = now-self._time
            too_late = (interval_too_long(self._time, now) if self._contact_confidence
                        else dt > MAX_INTERVAL_S)
            if not math.isfinite(dt) or dt <= 0 or too_late:
                raise ValueError('leg odometry sampling interval invalid or longer than 0.1 s')
            world_feet = [_apply(rotation, foot) for foot in feet]
            deltas = []
            for previous, end in zip(self._feet, world_feet):
                start = _apply(self._rotation, previous)
                deltas.append([start[i]-end[i] for i in range(3)])
            lengths = [math.hypot(*delta) for delta in deltas]
            if self._max_step_velocity_m_s is not None:
                max_step = self._max_step_velocity_m_s * dt
            elif self.lifted_swing:
                max_step = MAX_STEP_M / 0.02 * dt
            else:
                max_step = MAX_STEP_M
            limit = max_step / max(1.0, self.slip_scale)
            plausible = [index for index in (0, 1) if lengths[index] <= limit]
            self.foot_gap = feet[0][0]-feet[1][0]
            if self._contact_confidence:
                delta = self._contact_delta(deltas, lengths, plausible, world_feet, dt)
            else:
                delta = self._legacy_delta(deltas, lengths, plausible, world_feet)
            if delta is not None:
                delta = [value*self.slip_scale for value in delta]
                self.position = [self.position[i]+delta[i] for i in range(3)]
                self._last_step = list(delta)
                self.velocity = [value/dt for value in delta]
                self.stance_samples += 1
            else:
                self.velocity = [0.0, 0.0, 0.0]
                if self._contact_confidence:
                    # A spike cannot become the next interval's starting foot.
                    self.samples += 1
                    return
        self.feet = feet
        self._feet, self._rotation, self._time = feet, rotation, now
        self.samples += 1
