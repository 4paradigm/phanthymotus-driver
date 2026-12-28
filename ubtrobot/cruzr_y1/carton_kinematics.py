"""Forward and inverse kinematics of the Cruzr Y1 arms, straight from the URDF.

Pure Python on purpose: the driver ships no numeric library. Angles are raw
URDF angles in radians; the symmetric degrees of the arm_control card are
converted by `mirror_signs`.
"""
import math
import xml.etree.ElementTree as ET

ARM = {
    'left': ('L_shoulder_pitch_joint', 'L_shoulder_roll_joint', 'L_shoulder_yaw_joint', 'L_elbow_roll_joint',
             'L_elbow_yaw_joint', 'L_wrist_roll_joint', 'L_wrist_pitch_joint'),
    'right': ('R_shoulder_pitch_joint', 'R_shoulder_roll_joint', 'R_shoulder_yaw_joint', 'R_elbow_roll_joint',
              'R_elbow_yaw_joint', 'R_wrist_roll_joint', 'R_wrist_pitch_joint'),
}
LIFT_JOINT = 'prismatic_joint'
ROOT_LINK = 'base_link'
# The same seven joint names, shoulder to wrist, that the arm_control card uses.
ARM_JOINT_FIELDS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_roll', 'elbow_yaw', 'wrist_roll',
                    'wrist_pitch')


def _numbers(text):
    return [float(v) for v in (text or '0 0 0').split()]


def _rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def _multiply(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))) for i in range(len(a)))


def _origin(xyz, rpy):
    matrix = [list(row) + [offset] for row, offset in zip(_rpy_matrix(rpy), xyz)]
    matrix.append([0.0, 0.0, 0.0, 1.0])
    return tuple(tuple(row) for row in matrix)


def _rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return ((t * x * x + c, t * x * y - s * z, t * x * z + s * y),
            (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
            (t * x * z - s * y, t * y * z + s * x, t * z * z + c))


def rotation_of(matrix):
    """A frame's rotation as three columns: where each of its axes points."""
    return [tuple(matrix[i][k] for i in range(3)) for k in range(3)]


def transpose(rotation):
    return [tuple(rotation[j][i] for j in range(3)) for i in range(3)]


def multiply_rotations(a, b):
    """Both given by their columns: the product's column j is a applied to b's column j."""
    return [tuple(sum(a[k][i] * b[j][k] for k in range(3)) for i in range(3)) for j in range(3)]


def turned_by(vector, rotation):
    """Where a vector given in a frame points once that frame is turned by `rotation`."""
    return [sum(rotation[k][i] * vector[k] for k in range(3)) for i in range(3)]


def _axis_rotation(axis, angle):
    matrix = [list(row) + [0.0] for row in _rotation(axis, angle)]
    matrix.append([0.0, 0.0, 0.0, 1.0])
    return tuple(tuple(row) for row in matrix)


class ArmModel:
    """One arm's chain from the robot base, including the torso lift joint."""

    def __init__(self, urdf, side):
        joints = {joint.get('name'): joint for joint in ET.fromstring(urdf).findall('joint')}
        self.names = list(ARM[side])
        self.limits = []
        self.origins = []
        self.axes = []
        self.types = []
        chain = [LIFT_JOINT] + self.names
        for name in chain:
            joint = joints[name]
            origin = joint.find('origin')
            xyz = _numbers(origin.get('xyz')) if origin is not None else [0.0, 0.0, 0.0]
            rpy = _numbers(origin.get('rpy')) if origin is not None else [0.0, 0.0, 0.0]
            axis = joint.find('axis')
            limit = joint.find('limit')
            self.origins.append(_origin(xyz, rpy))
            self.axes.append(_numbers(axis.get('xyz')) if axis is not None else [0.0, 0.0, 1.0])
            self.types.append(joint.get('type'))
            self.limits.append((float(limit.get('lower')), float(limit.get('upper'))) if limit is not None else None)
        self.lift_index = 0

    def frames(self, q, lift):
        """World transforms of every joint frame and of the wrist, for joint values q."""
        transform = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        frames = []
        values = [lift] + list(q)
        for index, (origin, axis, kind) in enumerate(zip(self.origins, self.axes, self.types)):
            transform = _multiply(transform, origin)
            frames.append(transform)
            motion = (_origin([v * values[index] for v in axis], [0.0, 0.0, 0.0]) if kind == 'prismatic'
                      else _axis_rotation(axis, values[index]))
            transform = _multiply(transform, motion)
        return frames, transform

    def forward(self, q, lift):
        return self.frames(q, lift)[1]

    def position(self, q, lift):
        matrix = self.forward(q, lift)
        return [matrix[i][3] for i in range(3)]

    def inverse(self, target, lift, seed=None, iterations=600, tolerance=0.0005, damping=0.05, orientation=None,
                turn_tolerance=0.0087):
        """Joint values that put the wrist at `target` (x, y, z in metres from the base).

        With `orientation`, the rotation the wrist frame is to have (three
        columns, saying where each of its axes is to point), the wrist is
        turned to it as well; `turn_tolerance` is how far off it may be, as
        the sine of the angle. Without it the wrist's orientation is left to
        whatever branch gets there. Several starting points are tried, because
        the arm has more than one branch; with `seed` that is the first, so
        that a solution near a known pose is found before any other. Returns
        None when no branch reaches the target within the URDF limits.
        """
        limits = self.limits[1:]
        low = [min(max(0.0, a), b) if a <= 0 <= b else (a + b) / 2 for a, b in limits]
        starts = [seed] if seed is not None else [low, [0.0] * 7]
        for a, b in limits:
            starts.append([(a + b) / 2 for a, b in limits])
            break
        best, best_error = None, None
        for start in starts:
            q = list(start)
            for _ in range(iterations):
                frames, wrist = self.frames(q, lift)
                error = [target[i] - wrist[i][3] for i in range(3)]
                distance = math.sqrt(sum(e * e for e in error))
                # How far the wrist is from the wanted turn: half the sum of
                # the cross products of the axes it has and the axes it is to have.
                turned = [0.0, 0.0, 0.0]
                if orientation is not None:
                    for have, want in zip(rotation_of(wrist), orientation):
                        turned[0] += (have[1] * want[2] - have[2] * want[1]) / 2
                        turned[1] += (have[2] * want[0] - have[0] * want[2]) / 2
                        turned[2] += (have[0] * want[1] - have[1] * want[0]) / 2
                off = distance + math.sqrt(sum(e * e for e in turned))
                if distance < tolerance and off - distance < turn_tolerance:
                    return q
                if best_error is None or off < best_error:
                    best, best_error = list(q), off
                columns = []
                for frame in frames[1:]:
                    axis = [frame[i][2] for i in range(3)]
                    origin = [frame[i][3] for i in range(3)]
                    offset = [wrist[i][3] - origin[i] for i in range(3)]
                    column = (axis[1] * offset[2] - axis[2] * offset[1],
                              axis[2] * offset[0] - axis[0] * offset[2],
                              axis[0] * offset[1] - axis[1] * offset[0])
                    columns.append(column + tuple(axis) if orientation is not None else column)
                whole = error + (turned if orientation is not None else [])
                jac_t_j = [[sum(columns[i][k] * columns[j][k] for k in range(len(whole))) for j in range(7)]
                           for i in range(7)]
                jac_t_e = [sum(columns[i][k] * whole[k] for k in range(len(whole))) for i in range(7)]
                for i in range(7):
                    jac_t_j[i][i] += damping * damping
                delta = _solve(jac_t_j, jac_t_e)
                step = max(abs(v) for v in delta)
                if step > 0.2:
                    delta = [v * 0.2 / step for v in delta]
                moved = False
                for i in range(7):
                    value = min(limits[i][1], max(limits[i][0], q[i] + delta[i]))
                    if value != q[i]:
                        moved = True
                    q[i] = value
                if not moved:
                    break
        return best if best_error is not None and best_error < tolerance * 5 else None


def _solve(matrix, vector):
    size = len(vector)
    rows = [list(matrix[i]) + [vector[i]] for i in range(size)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda r: abs(rows[r][column]))
        if abs(rows[pivot][column]) < 1e-12:
            rows[column][column] += 1e-9
            pivot = column
        rows[column], rows[pivot] = rows[pivot], rows[column]
        for r in range(size):
            if r != column:
                factor = rows[r][column] / rows[column][column]
                for c in range(column, size + 1):
                    rows[r][c] -= factor * rows[column][c]
    return [rows[i][size] / rows[i][i] for i in range(size)]


def _zero_pose(model):
    """Origin and axis, in the base frame, of every arm joint with all joints at zero."""
    frames, _ = model.frames([0.0] * 7, 0.0)
    out = []
    for index in range(1, 8):
        frame, axis = frames[index], model.axes[index]
        origin = [frame[i][3] for i in range(3)]
        world_axis = [sum(frame[i][k] * axis[k] for k in range(3)) for i in range(3)]
        out.append((origin, world_axis))
    return out


def mirror_signs(urdf):
    """+1 where a right joint turns the same way as its left twin, -1 where mirrored.

    The same rule as the arm_control card, so both cards share one convention:
    across the robot's centre line an axis maps to (-x, +y, -z); a right axis
    equal to that of its left twin takes +1, an opposed one takes -1.
    """
    left, right = _zero_pose(ArmModel(urdf, 'left')), _zero_pose(ArmModel(urdf, 'right'))
    signs = []
    for (lp, la), (rp, ra) in zip(left, right):
        if max(abs(rp[0] - lp[0]), abs(rp[1] + lp[1]), abs(rp[2] - lp[2])) > 1e-3:
            return None
        dot = ra[0] * -la[0] + ra[1] * la[1] + ra[2] * -la[2]
        if dot > 0.999:
            signs.append(1.0)
        elif dot < -0.999:
            signs.append(-1.0)
        else:
            return None
    return tuple(signs)


def left_raw_to_symmetric_deg(q_raw):
    """The arm_control card reads the left arm in raw URDF degrees."""
    return [math.degrees(value) for value in q_raw]


def symmetric_deg_to_left_raw(q_sym):
    return [math.radians(value) for value in q_sym]


def right_raw_to_symmetric_deg(q_raw, signs):
    """On the right arm the card multiplies each raw angle by its mirror sign."""
    return [math.degrees(value) * sign for value, sign in zip(q_raw, signs)]


def symmetric_deg_to_right_raw(q_sym, signs):
    return [math.radians(value) * sign for value, sign in zip(q_sym, signs)]
