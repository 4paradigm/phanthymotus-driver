"""The arms of the Cruzr Y1 as the robot model describes them, read from the model.

What is read: the limits of the fourteen arm joints, how the right arm mirrors
the left, and where each joint sits and about which axis it turns. From the
last of these the self-collision model of arm_collision is built.

Read from the URDF XML, and nothing is assumed in place of it: a model that is
missing, malformed, or short of a joint is an error, and the card that asked
for it does not move the arms.

Taken as it is from the arm_control card, where it was first written, so that
the teach card can check the arms against the robot without going through
that card.
"""
from __future__ import annotations

import itertools
import math
import xml.etree.ElementTree as ET

from arm_collision import _IDENTITY, ArmCollisionModel, _axis_rotation, _mat_mul, _mat_vec
from joint_contract import LIFT_MODEL_NAME

LEFT_ARM_JOINTS = (
    'L_shoulder_pitch_joint',
    'L_shoulder_roll_joint',
    'L_shoulder_yaw_joint',
    'L_elbow_roll_joint',
    'L_elbow_yaw_joint',
    'L_wrist_roll_joint',
    'L_wrist_pitch_joint',
)
RIGHT_ARM_JOINTS = (
    'R_shoulder_pitch_joint',
    'R_shoulder_roll_joint',
    'R_shoulder_yaw_joint',
    'R_elbow_roll_joint',
    'R_elbow_yaw_joint',
    'R_wrist_roll_joint',
    'R_wrist_pitch_joint',
)
ALL_ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

ARM_JOINT_FIELDS = (
    'shoulder_pitch',
    'shoulder_roll',
    'shoulder_yaw',
    'elbow_roll',
    'elbow_yaw',
    'wrist_roll',
    'wrist_pitch',
)


# The box around the passive clamp, in metres from the wrist pitch joint: along the
# flange axis (wrist -X), towards the clamping line (wrist +Z), and towards the tray
# (wrist +Y on the left arm, -Y on the right). From the maker's drawing and the wrist
# mesh; parts without a dimension are scaled off the drawing. The spring levers are
# taken at any angle. The mounting depth is not settled: the wrist mesh and the drawing
# put the clamping line at 154 mm, the factory end_effector_params.yaml at 141.5 mm.
# The box begins at the nearer flange face and ends where the farther one puts the tray.
# Not covered: the front hook the factory file lists at 282 mm, and anything carried.
CLAMP_BOX = ((0.0935, 0.2045), (-0.032, 0.075), (-0.040, 0.140))
# Few, large spheres keep the check of a long recording affordable.
CLAMP_CELLS = (2, 2, 3)


class ClampedArmCollisionModel(ArmCollisionModel):
    """The arms with a passive clamp on each wrist, and the upper arm checked against the body.

    Within the URDF limits the upper arm can come up against the column and the head. The two
    shoulder links before it are mounted on the torso and stay clear of everything else.
    """
    first_link_near_body = 2

    def __init__(self, chains, lift_origin):
        super().__init__(chains, lift_origin)
        sizes = [(high - low) / n for (low, high), n in zip(CLAMP_BOX, CLAMP_CELLS)]
        self.clamp_radius = math.hypot(*sizes) / 2
        wrist = chains['left'][6][0]
        # Zero pose, left arm, lift frame: flange axis +x, clamping line -y, tray -z.
        self.clamp_centers = tuple(
            (wrist[0] + along, wrist[1] - line, wrist[2] - tray)
            for along, line, tray in itertools.product(*(
                [low + size * (i + 0.5) for i in range(n)]
                for (low, _), size, n in zip(CLAMP_BOX, sizes, CLAMP_CELLS))))
        # The clamp reaches farther than the bare arm. The links laid end to end bound
        # its distance from every joint in any pose, so check_path cannot step over a contact.
        origins = [origin for origin, _ in chains['left']]
        self.reach_m = max(self.reach_m, sum(map(math.dist, origins, origins[1:]))
                           + max(math.dist(wrist, center) for center in self.clamp_centers))

    def _spheres(self, side, angles):
        rot, pos = _IDENTITY, (0.0, 0.0, 0.0)
        for (origin, axis), angle in zip(self.chains[side], angles):
            joint_rot = _axis_rotation(axis, angle)
            shift = tuple(o - r for o, r in zip(origin, _mat_vec(joint_rot, origin)))
            pos = tuple(p + s for p, s in zip(pos, _mat_vec(rot, shift)))
            rot = _mat_mul(rot, joint_rot)
        mirror = 1.0 if side == 'left' else -1.0
        return super()._spheres(side, angles) + [
            (6, tuple(a + b for a, b in zip(_mat_vec(rot, (x, y * mirror, z)), pos)), self.clamp_radius)
            for x, y, z in self.clamp_centers]


def _rot_x(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _rpy_matrix(roll: float, pitch: float, yaw: float):
    return _mat_mul(_mat_mul(_rot_z(yaw), _rot_y(pitch)), _rot_x(roll))


def _parse_vec3(raw: str | None, default: tuple[float, float, float], label: str) -> tuple[float, float, float]:
    if raw is None:
        return default
    parts = raw.split()
    if len(parts) != 3:
        raise ValueError(f'urdf_invalid_vector:{label}')
    values = tuple(float(part) for part in parts)
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f'urdf_nonfinite_vector:{label}')
    return values


def _chain_zero_pose(joints_by_name: dict[str, ET.Element], names: tuple[str, ...]):
    """Compute each joint's zero-pose position and unit rotation axis in root frame."""
    rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    pos = (0.0, 0.0, 0.0)
    expected_parent = None
    out = []
    for name in names:
        elem = joints_by_name[name]
        parent_el = elem.find('parent')
        child_el = elem.find('child')
        if parent_el is None or child_el is None:
            raise ValueError(f'urdf_missing_links:{name}')
        parent_link = parent_el.attrib.get('link')
        child_link = child_el.attrib.get('link')
        if not parent_link or not child_link:
            raise ValueError(f'urdf_empty_links:{name}')
        if expected_parent is not None and parent_link != expected_parent:
            raise ValueError(f'urdf_discontinuous_chain:{name}')
        expected_parent = child_link

        origin = elem.find('origin')
        xyz = _parse_vec3(origin.attrib.get('xyz') if origin is not None else None, (0.0, 0.0, 0.0), f'{name}.xyz')
        rpy = _parse_vec3(origin.attrib.get('rpy') if origin is not None else None, (0.0, 0.0, 0.0), f'{name}.rpy')
        axis_el = elem.find('axis')
        axis = _parse_vec3(axis_el.attrib.get('xyz') if axis_el is not None else None, (1.0, 0.0, 0.0), f'{name}.axis')
        norm = math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2)
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError(f'urdf_zero_axis:{name}')
        unit_axis = (axis[0] / norm, axis[1] / norm, axis[2] / norm)

        offset = _mat_vec(rot, xyz)
        pos = (pos[0] + offset[0], pos[1] + offset[1], pos[2] + offset[2])
        rot = _mat_mul(rot, _rpy_matrix(*rpy))
        world_axis = _mat_vec(rot, unit_axis)
        out.append((parent_link, pos, world_axis))
    return out


def derive_arm_mirror_signs(left_chain, right_chain) -> tuple[float, ...]:
    """Derive sagittal-plane (XZ) right-arm mirror signs from URDF joint axes.

    Under reflection M = diag(1, -1, 1) (det = -1), a position p maps to
    (px, -py, pz) while an axial rotation vector a maps to det(M)*M*a =
    (-ax, +ay, -az). A matching right-arm axis takes sign +1; an opposed axis
    takes sign -1. Raises ValueError if symmetry cannot be proved.
    """
    signs: list[float] = []
    for field, (_, lp, la), (_, rp, ra) in zip(ARM_JOINT_FIELDS, left_chain, right_chain):
        pos_err = max(abs(rp[0] - lp[0]), abs(rp[1] + lp[1]), abs(rp[2] - lp[2]))
        if pos_err > 1e-3:
            raise ValueError(f'asymmetric_joint_origin:{field}')
        expected_ra = (-la[0], la[1], -la[2])
        dot = ra[0] * expected_ra[0] + ra[1] * expected_ra[1] + ra[2] * expected_ra[2]
        if abs(dot) <= 0.999:
            raise ValueError(f'asymmetric_joint_axis:{field}')
        signs.append(math.copysign(1.0, dot))
    return tuple(signs)


def parse_arm_urdf(
    urdf_source: str | None, *, velocity_limits: dict[str, float] | None = None,
) -> tuple[dict[str, tuple[float, float]], tuple[float, ...], ArmCollisionModel]:
    """Parse joint limits, mirror signs and the self-collision model from URDF XML.

    Fail closed: raises ValueError / ET.ParseError when the URDF is missing,
    malformed, lacks valid limits for any of the 14 arm joints, or its arms are
    not mirror images on the lift.
    """
    if not isinstance(urdf_source, str) or not urdf_source.strip():
        raise ValueError('arm_urdf_unavailable')
    root = ET.fromstring(urdf_source)
    if root.tag != 'robot':
        raise ValueError('arm_urdf_root_must_be_robot')

    joints_by_name: dict[str, ET.Element] = {}
    for joint in root.findall('joint'):
        name = joint.attrib.get('name')
        if not name:
            continue
        if name in joints_by_name:
            raise ValueError(f'arm_urdf_duplicate_joint:{name}')
        joints_by_name[name] = joint

    limits_rad: dict[str, tuple[float, float]] = {}
    velocities = {}
    for name in ALL_ARM_JOINTS:
        elem = joints_by_name.get(name)
        if elem is None:
            raise ValueError(f'arm_urdf_joint_missing:{name}')
        if elem.attrib.get('type') != 'revolute':
            raise ValueError(f'arm_urdf_joint_not_revolute:{name}')
        limit = elem.find('limit')
        if limit is None or 'lower' not in limit.attrib or 'upper' not in limit.attrib:
            raise ValueError(f'arm_urdf_limits_missing:{name}')
        low = float(limit.attrib['lower'])
        high = float(limit.attrib['upper'])
        if not math.isfinite(low) or not math.isfinite(high) or low >= high:
            raise ValueError(f'arm_urdf_limits_invalid:{name}')
        limits_rad[name] = (low, high)
        velocity = float(limit.get('velocity', 'nan'))
        if not math.isfinite(velocity) or velocity <= 0:
            raise ValueError(f'arm_urdf_velocity_invalid:{name}')
        velocities[name] = velocity

    lift = joints_by_name.get(LIFT_MODEL_NAME)
    if lift is None:
        raise ValueError(f'arm_urdf_joint_missing:{LIFT_MODEL_NAME}')
    (_, lift_origin, _), = _chain_zero_pose(joints_by_name, (LIFT_MODEL_NAME,))
    left_chain = _chain_zero_pose(joints_by_name, LEFT_ARM_JOINTS)
    right_chain = _chain_zero_pose(joints_by_name, RIGHT_ARM_JOINTS)
    if not left_chain[0][0] == right_chain[0][0] == lift.find('child').get('link'):
        raise ValueError('arm_root_is_not_the_lift')
    model = ClampedArmCollisionModel(
        {side: [joint[1:] for joint in chain] for side, chain in (('left', left_chain), ('right', right_chain))},
        lift_origin)
    signs = derive_arm_mirror_signs(left_chain, right_chain)
    if velocity_limits is not None:
        velocity_limits.update(velocities)
    return limits_rad, signs, model
