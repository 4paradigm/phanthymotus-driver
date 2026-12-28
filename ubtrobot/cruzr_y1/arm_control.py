"""Customer-facing dual-arm joint angle control card for UBTECH Cruzr Y1.

Reuses Y1's BuiltinSkillPlugin / native_skills.py Motion workflow runner,
MotionGate, and confirm_motion contract. All joint limits and sagittal mirror
signs are derived from the loaded URDF XML (fail closed when unavailable).

Customer inputs, info.current_deg, and returned target_deg use symmetric
coordinates in degrees: left arm matches raw URDF angles; right arm equals
raw URDF angle * mirror_signs[i] so identical numbers produce mirrored motion.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

from arm_collision import ArmCollisionModel, _mat_mul, _mat_vec
from cards import BuiltinSkillPlugin, FactoryMotionPlugin
from common.vendor_runtime import action_schema, tool
from device import _finite_number, _motion_schema, _require_confirmation, WorkerError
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
ARM_JOINT_DESCRIPTIONS = (
    'Shoulder swing forward/back',
    'Raise arm out to the side',
    'Upper-arm twist',
    'Elbow bend',
    'Forearm twist',
    'Wrist side-to-side',
    'Wrist up/down',
)
# Zero pose and sign from the URDF joint axes, in symmetric coordinates.
ARM_JOINT_REFERENCES = {
    'shoulder_pitch': '-90 = arm hanging down, 0 = arm level forward, 90 = arm straight up. ',
    'shoulder_roll': 'With the arm hanging, 0 = at the side, -90 = level out to the side. ',
    'shoulder_yaw': 'With the arm hanging, a negative elbow_roll bends the forearm inward at 0, forward at -90, backward at 90. ',
    'elbow_roll': '0 = straight, negative bends the forearm to the side set by shoulder_yaw (inward at 0). ',
}

DEFAULT_HOLD_LIMIT_TOLERANCE_DEG = 0.5
MOVE_COMPONENTS_ACTION = 'move_components_json'
# The widest joint range (330 deg) takes about 8 s at the measured average of 40 deg/s.
# What the arm does if the factory times out in mid-move is not verified.
MOVE_TIMEOUT_MS = 35000
# A move is planned from the measured angles, so they must be recent and the arms at rest.
# Both limits are estimates: samples arrive every 33 ms; joints at rest read up to
# 0.01 rad/s and moves peak at 1.0-1.5 rad/s.
MAX_START_AGE_S = 0.2
MAX_START_SPEED_RAD_S = 0.05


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
    urdf_source: str | None,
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

    lift = joints_by_name.get(LIFT_MODEL_NAME)
    if lift is None:
        raise ValueError(f'arm_urdf_joint_missing:{LIFT_MODEL_NAME}')
    (_, lift_origin, _), = _chain_zero_pose(joints_by_name, (LIFT_MODEL_NAME,))
    left_chain = _chain_zero_pose(joints_by_name, LEFT_ARM_JOINTS)
    right_chain = _chain_zero_pose(joints_by_name, RIGHT_ARM_JOINTS)
    if not left_chain[0][0] == right_chain[0][0] == lift.find('child').get('link'):
        raise ValueError('arm_root_is_not_the_lift')
    model = ArmCollisionModel(
        {side: [joint[1:] for joint in chain] for side, chain in (('left', left_chain), ('right', right_chain))},
        lift_origin)
    return limits_rad, derive_arm_mirror_signs(left_chain, right_chain), model


class ArmControlPlugin(BuiltinSkillPlugin):
    """Customer-facing Y1 arm joint control card backed by native Motion skills."""

    NAME = 'arm_control'
    DESCRIPTION = (
        'Y1 dual-arm joint angle control. Targets are absolute joint angles in '
        'degrees, not offsets from the current pose, in symmetric coordinates '
        '(same value produces mirrored left/right motion). Supports single-arm, '
        'symmetric dual-arm, and 14-joint independent targets within URDF '
        'limits. The factory controller sets the speed and turns all joints '
        'together from the current to the target angles. move and move_separate '
        'are rejected if an arm would come within 2 cm of the other arm, the '
        'torso, the head, the column or the chassis on the way (parts that start '
        'within 2.5 cm may pass up to 5 mm closer). People, objects, carried '
        'loads and home are not checked.'
    )
    MOTION_ACTIONS = ('move', 'move_separate', 'home')
    PRESETS = FactoryMotionPlugin.PRESETS

    def __init__(self, config, worker, gate, urdf, notify=None):
        cfg = dict(config or {})
        super().__init__(cfg, worker, self.NAME, 'Motion', gate=gate, notify=notify)
        self._send_completion = self.notify
        self.notify = self._notify_with_joints
        self.hold_limit_tolerance_deg = _finite_number(
            cfg.get('hold_limit_tolerance_deg', DEFAULT_HOLD_LIMIT_TOLERANCE_DEG),
            'hold_limit_tolerance_deg',
        )
        if self.hold_limit_tolerance_deg < 0:
            raise ValueError('arm_control hold_limit_tolerance_deg must not be negative')

        self._joints_subscribed = False
        self._release_after_move = False
        self.home_preset, self.home_preset_error = self._parse_home_preset(cfg.get('home_preset'))

        self.limits_rad: dict[str, tuple[float, float]] = {}
        self.mirror_signs: tuple[float, ...] = ()
        self.collision_model: ArmCollisionModel | None = None
        self.urdf_error = ''
        try:
            self.limits_rad, self.mirror_signs, self.collision_model = parse_arm_urdf(urdf)
        except (ValueError, KeyError, ET.ParseError) as exc:
            self.urdf_error = str(exc)

    @classmethod
    def _parse_home_preset(cls, raw):
        if raw is None or raw == '':
            return None, ''
        if not isinstance(raw, str):
            return None, 'home_preset_must_be_string'
        preset = cls.PRESETS.get(raw)
        if preset is None:
            return None, f'home_preset_unknown:{raw}'
        if preset.get('blocked_reason'):
            return None, f'home_preset_blocked:{raw}:{preset["blocked_reason"]}'
        return raw, ''

    def _action_name(self):
        return 'execute'

    def _instruction(self, args):
        instruction = args.get('_instruction')
        if not isinstance(instruction, dict):
            raise ValueError('arm_control_instruction_missing')
        return instruction

    def _arm_sign(self, arm_side: str, index: int) -> float:
        return 1.0 if arm_side == 'left' else self.mirror_signs[index]

    def _symmetric_limits_deg(self, arm_side: str, index: int) -> tuple[float | None, float | None]:
        names = LEFT_ARM_JOINTS if arm_side == 'left' else RIGHT_ARM_JOINTS
        bounds = self.limits_rad.get(names[index])
        if bounds is None:
            return (None, None)
        sign = self._arm_sign(arm_side, index)
        a = math.degrees(bounds[0]) * sign
        b = math.degrees(bounds[1]) * sign
        return (min(a, b), max(a, b))

    def schema_joint_limits_deg(self) -> dict[str, tuple[float, float]]:
        out: dict[str, tuple[float, float]] = {}
        for idx, field in enumerate(ARM_JOINT_FIELDS):
            l_lo, l_hi = self._symmetric_limits_deg('left', idx)
            if l_lo is not None and l_hi is not None:
                out[f'l_{field}'] = (l_lo, l_hi)
            r_lo, r_hi = self._symmetric_limits_deg('right', idx)
            if r_lo is not None and r_hi is not None:
                out[f'r_{field}'] = (r_lo, r_hi)
        return out

    def _to_symmetric_deg_map(self, raw_by_joint: dict[str, float]) -> dict[str, float]:
        out: dict[str, float] = {}
        for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)):
            for idx, (name, field) in enumerate(zip(names, ARM_JOINT_FIELDS)):
                if name in raw_by_joint:
                    out[f'{arm_side[0]}_{field}'] = round(
                        math.degrees(raw_by_joint[name]) * self._arm_sign(arm_side, idx), 2)
        return out

    def get_tool(self):
        def fmt_range(bounds: tuple[float | None, float | None]) -> str:
            low, high = bounds
            if low is None or high is None:
                return 'unavailable'
            return f'[{low:.1f}, {high:.1f}]'

        def separate_prop(arm_side: str, index: int) -> dict:
            low, high = self._symmetric_limits_deg(arm_side, index)
            meaning = ARM_JOINT_DESCRIPTIONS[index]
            reference = ARM_JOINT_REFERENCES.get(ARM_JOINT_FIELDS[index], '')
            side_word = 'Left' if arm_side == 'left' else 'Right'
            if low is None or high is None:
                return {
                    'type': 'number',
                    'title': f'{side_word} {meaning.lower()} (deg)',
                    'description': f'{side_word} {meaning.lower()}, deg. Range unavailable (URDF not loaded).',
                }
            return {
                'type': 'number',
                'title': f'{side_word} {meaning.lower()} (deg)',
                'description': f'{side_word} {meaning.lower()}, absolute deg. {reference}Range {fmt_range((low, high))}. Empty keeps the current angle.',
                'minimum': math.ceil(low * 1000.0) / 1000.0,
                'maximum': math.floor(high * 1000.0) / 1000.0,
            }

        def shared_prop(index: int) -> dict:
            meaning = ARM_JOINT_DESCRIPTIONS[index]
            reference = ARM_JOINT_REFERENCES.get(ARM_JOINT_FIELDS[index], '')
            left = self._symmetric_limits_deg('left', index)
            right = self._symmetric_limits_deg('right', index)
            if left[0] is None:
                return {
                    'type': 'number',
                    'title': f'{meaning} (deg)',
                    'description': f'{meaning}, deg. Range unavailable (URDF not loaded).',
                }
            if abs(left[0] - right[0]) < 0.05 and abs(left[1] - right[1]) < 0.05:
                range_desc = f'Range {fmt_range(left)}'
            else:
                range_desc = f'Range L {fmt_range(left)}, R {fmt_range(right)}'
            bounds = (*left, *right)
            return {
                'type': 'number',
                'title': f'{meaning} (deg)',
                'description': f'{meaning}, absolute deg. {reference}{range_desc}. Empty keeps the current angle.',
                'minimum': math.ceil(min(bounds) * 1000.0) / 1000.0,
                'maximum': math.floor(max(bounds) * 1000.0) / 1000.0,
            }

        shared_fields = {field: shared_prop(i) for i, field in enumerate(ARM_JOINT_FIELDS)}
        separate_fields = {
            **{f'l_{field}': separate_prop('left', i) for i, field in enumerate(ARM_JOINT_FIELDS)},
            **{f'r_{field}': separate_prop('right', i) for i, field in enumerate(ARM_JOINT_FIELDS)},
        }

        properties = {
            'side': {
                'type': 'string',
                'title': 'Arm side',
                'enum': ['left', 'right', 'both'],
                'default': 'left',
                'description': 'Arm selection: left, right, or mirrored both (symmetric coordinates).',
            },
            **shared_fields,
            **separate_fields,
        }
        actions = {
            'start': ([], 'Subscribe to joint feedback and check URDF limit readiness.'),
            'info': ([], 'Read current joint angles (symmetric deg), limits, configuration, and latest workflow status.'),
            'move': (['side', *shared_fields],
                     'Move left, right, or mirrored both arms using symmetric target angles (deg); empty joints hold current angle.'),
            'move_separate': (list(separate_fields),
                              'Move left and right arms independently using symmetric target angles (deg); empty joints hold current angle.'),
            'home': ([],
                     'Move to the configured factory home preset, without the self-collision check of this card. Rejected if home_preset is not configured.'),
            'stop': ([], 'Request cancellation of the active arm workflow and release joint subscription. A move in progress may still finish.'),
            'cancel': ([], 'Request cancellation of the active arm workflow. A move in progress may still finish; this is not an emergency stop.'),
            'action_status': ([], 'Query the active or latest arm workflow status.'),
        }
        schema = action_schema(actions, properties)
        _motion_schema(schema, self.MOTION_ACTIONS)
        completion_timeout = FactoryMotionPlugin.PRESET_TIMEOUT_MS // 1000 + 30
        schema.update({
            'x-resource': ['arm_l', 'arm_r'],
            'x-is-dangerous': True,
            'x-completion': {'actions': list(self.MOTION_ACTIONS), 'timeout': completion_timeout},
        })
        return tool(self.NAME, 'actuator', self.DESCRIPTION, schema)

    def _read_current_joints(self, at_rest: bool = False) -> dict[str, float]:
        """Measured positions; at_rest also requires a recent sample with both arms still."""
        try:
            raw = self.worker.call('joints.latest')
        except WorkerError:
            with self.lock:
                subscribed = self._joints_subscribed
            if subscribed:
                # A restarted worker has lost this subscription; restore it for the next read.
                self.worker.call('joints.start', owner=self.NAME)
            raise
        if not isinstance(raw, dict):
            raise RuntimeError('joints_feedback_invalid')
        states = raw.get('states')
        if not isinstance(states, list):
            raise RuntimeError('joints_feedback_states_missing')
        positions: dict[str, float] = {}
        speeds: dict[str, float] = {}
        for item in states:
            if not isinstance(item, dict):
                continue
            name = item.get('joint_id')
            pos = item.get('position')
            if isinstance(name, str) and not isinstance(pos, bool) and isinstance(pos, (int, float)) and math.isfinite(pos):
                positions[name] = float(pos)
                if 'velocity' in item:
                    speeds[name] = abs(item['velocity'])

        missing = [name for name in (*ALL_ARM_JOINTS, LIFT_MODEL_NAME) if name not in positions]
        if missing:
            raise RuntimeError('joints_feedback_missing:' + ','.join(missing))
        if at_rest:
            age = raw['transport']['receive_age_s']
            if age > MAX_START_AGE_S:
                raise RuntimeError(f'joints_feedback_too_old: {age:.2f} s, limit {MAX_START_AGE_S} s')
            unknown = [name for name in ALL_ARM_JOINTS if name not in speeds]
            if unknown:
                raise RuntimeError('joints_feedback_velocity_missing:' + ','.join(unknown))
            moving = [name for name in ALL_ARM_JOINTS if speeds[name] > MAX_START_SPEED_RAD_S]
            if moving:
                raise RuntimeError('arm_not_at_rest:' + ','.join(moving))
        return positions

    def _validate_arm_target(
        self,
        arm_side: str,
        names: tuple[str, ...],
        values: list[float],
        commanded: set[str],
    ) -> list[float]:
        hold_tol = math.radians(self.hold_limit_tolerance_deg)
        prefix = 'l' if arm_side == 'left' else 'r'
        out: list[float] = []
        for idx, (name, value) in enumerate(zip(names, values)):
            low, high = self.limits_rad[name]
            label = f'{prefix}_{ARM_JOINT_FIELDS[idx]}'
            sign = self._arm_sign(arm_side, idx)
            disp_lo, disp_hi = sorted((math.degrees(low) * sign, math.degrees(high) * sign))
            disp_val = math.degrees(value) * sign

            if name not in commanded and not low <= value <= high:
                distance = low - value if value < low else value - high
                if distance <= hold_tol:
                    value = min(max(value, low), high)
                else:
                    raise ValueError(
                        f'{label}: current position {disp_val:.2f} deg is outside URDF limit '
                        f'[{disp_lo:.2f}, {disp_hi:.2f}] deg'
                    )
            if not low <= value <= high:
                raise ValueError(
                    f'{label}: target {disp_val:.2f} deg is outside URDF limit '
                    f'[{disp_lo:.2f}, {disp_hi:.2f}] deg'
                )
            out.append(value)
        return out

    def _joint_targets(self, updates: dict[str, dict[str, float]]) -> dict[str, list[float]]:
        """Full raw targets per named arm, checked for limits and self-collision on the way.

        Joints without an update hold their current angle.
        """
        current = self._read_current_joints(at_rest=True)
        start = {
            arm_side: [current[name] for name in names]
            for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS))
        }
        targets = {
            arm_side: self._validate_arm_target(
                arm_side, names, [updates[arm_side].get(n, current[n]) for n in names], set(updates[arm_side]))
            for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)) if updates.get(arm_side)
        }
        self.collision_model.check_path(start, {**start, **targets}, current[LIFT_MODEL_NAME])
        return targets

    def _build_joint_instruction(self, targets: dict[str, list[float]]) -> dict:
        return {
            'actionId': MOVE_COMPONENTS_ACTION,
            'args': {
                'component_names': [f'{side}_arm' for side in targets],
                # 1 = straight to the goal, without a factory self-collision check.
                # 0 ignores these goals; 2 crashes robot_app on a single goal.
                'mode': 1,
                'goals': [[value for target in targets.values() for value in target]],
                # Required by the factory but ignored in mode 1.
                'durations': [1.0],
            },
            'completionTimeoutMs': MOVE_TIMEOUT_MS,
        }

    def _target_deg_from_targets(self, targets: dict[str, list[float]]) -> dict[str, float]:
        return self._to_symmetric_deg_map({
            name: value
            for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS))
            for name, value in zip(names, targets.get(arm_side, ()))
        })

    def _plan_motion(self, action: str, args: dict) -> tuple[dict, dict]:
        self._require_urdf()

        if action == 'home':
            if self.home_preset_error:
                raise ValueError(self.home_preset_error)
            if not self.home_preset:
                raise ValueError('arm_control_home_not_configured')
            self._read_current_joints(at_rest=True)
            instruction = {
                'actionId': 'avatar/' + self.home_preset,
                'args': {},
                'completionTimeoutMs': FactoryMotionPlugin.PRESET_TIMEOUT_MS,
            }
            return instruction, {
                'action': 'home',
                'side': 'both',
                'preset_id': self.home_preset,
                'target_deg': None,
            }

        if action == 'move':
            side = args.get('side', 'left')
            if side not in ('left', 'right', 'both'):
                raise ValueError('side must be left, right, or both')
            shared_updates: dict[int, float] = {}
            for idx, field in enumerate(ARM_JOINT_FIELDS):
                if args.get(field) is not None:
                    shared_updates[idx] = _finite_number(args[field], field)
            if not shared_updates:
                raise ValueError('at_least_one_arm_joint_required')

            sides = ('left', 'right') if side == 'both' else (side,)
            updates = {}
            for arm_side in sides:
                names = LEFT_ARM_JOINTS if arm_side == 'left' else RIGHT_ARM_JOINTS
                updates[arm_side] = {
                    names[idx]: math.radians(deg_val * self._arm_sign(arm_side, idx))
                    for idx, deg_val in shared_updates.items()
                }
            targets = self._joint_targets(updates)
            return self._build_joint_instruction(targets), {
                'action': 'move',
                'side': side,
                'target_deg': self._target_deg_from_targets(targets),
            }

        # action == 'move_separate'
        left_updates: dict[str, float] = {}
        right_updates: dict[str, float] = {}
        for idx, field in enumerate(ARM_JOINT_FIELDS):
            l_key, r_key = f'l_{field}', f'r_{field}'
            if args.get(l_key) is not None:
                left_updates[LEFT_ARM_JOINTS[idx]] = math.radians(_finite_number(args[l_key], l_key))
            if args.get(r_key) is not None:
                right_updates[RIGHT_ARM_JOINTS[idx]] = math.radians(
                    _finite_number(args[r_key], r_key) * self.mirror_signs[idx]
                )
        if not left_updates and not right_updates:
            raise ValueError('at_least_one_arm_joint_required')

        targets = self._joint_targets({'left': left_updates, 'right': right_updates})
        return self._build_joint_instruction(targets), {
            'action': 'move_separate',
            'side': 'both' if len(targets) == 2 else next(iter(targets)),
            'target_deg': self._target_deg_from_targets(targets),
        }

    def _require_urdf(self) -> None:
        if self.urdf_error:
            raise RuntimeError('arm_urdf_limits_unavailable:' + self.urdf_error)

    def _current_deg(self) -> dict[str, float]:
        self._require_urdf()
        return self._to_symmetric_deg_map(self._read_current_joints())

    def _notify_with_joints(self, ident, status, result, name) -> None:
        """Report the measured joint angles with every terminal workflow result."""
        try:
            measured = {'current_deg': self._current_deg()}
        except (ValueError, RuntimeError, WorkerError) as exc:
            measured = {'joints_error': str(exc)}
        self._send_completion(ident, status, {**measured, **result}, name)

    def _release_joints(self) -> None:
        self.worker.call('joints.stop', owner=self.NAME)
        with self.lock:
            self._joints_subscribed = False

    def _run(self, ident, instruction):
        super()._run(ident, instruction)
        with self.lock:
            release = self._release_after_move and self.active is None
            if release:
                self._release_after_move = False
        if release:
            try:
                self._release_joints()
            except (ValueError, RuntimeError, WorkerError) as exc:
                print(f'[arm_control] joint subscription release failed, stop again to retry: {exc}', flush=True)

    def dispatch(self, action, args):
        args = args or {}
        if action in ('cancel', 'action_status'):
            return super().dispatch(action, args)

        if action == 'stop':
            result = super().dispatch('stop', args)
            with self.lock:
                if self.active is not None:
                    # A move can outlive the stop request; keep feedback until it ends.
                    self._release_after_move = self._joints_subscribed
                    return result
                subscribed = self._joints_subscribed
            if subscribed:
                try:
                    self._release_joints()
                except (ValueError, RuntimeError, WorkerError) as exc:
                    if isinstance(result, dict) and result.get('state') == 'error':
                        return result
                    return {'state': 'error', 'error': str(exc), 'physical_state': 'subscription_stop_unconfirmed'}
            return result

        if action == 'start':
            try:
                self._require_urdf()
            except RuntimeError as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                self._release_after_move = False
            try:
                self.worker.call('joints.start', owner=self.NAME)
            except (ValueError, RuntimeError, WorkerError) as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                self._joints_subscribed = True
            joints_ready = False
            joints_error = ''
            try:
                self._read_current_joints()
                joints_ready = True
            except (ValueError, RuntimeError, WorkerError) as exc:
                joints_error = str(exc)
            out = {
                'state': 'ready',
                'limits_loaded': True,
                'home_configured': bool(self.home_preset),
                'joints_ready': joints_ready,
            }
            if joints_error:
                out['joints_error'] = joints_error
            return out

        if action == 'info':
            with self.lock:
                active, latest = self.active, self.latest
            joints_fresh = False
            joints_error = ''
            current_deg = None
            try:
                current_deg = self._current_deg()
                joints_fresh = True
            except (ValueError, RuntimeError, WorkerError) as exc:
                joints_error = str(exc)
            out = {
                'state': 'running' if active else ('ready' if (self.limits_rad and joints_fresh) else 'unavailable'),
                'joints_fresh': joints_fresh,
                'current_deg': current_deg,
                'active': active,
                'latest': latest,
                'limits_loaded': bool(self.limits_rad),
                'limits_deg': self.schema_joint_limits_deg(),
                'mirror_signs': list(self.mirror_signs),
                'home_preset': self.home_preset,
            }
            if self.urdf_error:
                out['urdf_error'] = self.urdf_error
            if joints_error:
                out['joints_error'] = joints_error
            return out

        if action not in self.MOTION_ACTIONS:
            return {'state': 'error', 'error': 'unknown action:' + str(action)}

        try:
            _require_confirmation(args)
            instruction, meta = self._plan_motion(action, args)
        except (ValueError, RuntimeError, WorkerError) as exc:
            return {'state': 'error', 'error': str(exc)}

        res = super().dispatch('execute', {'confirm_motion': True, '_instruction': instruction})
        if isinstance(res, dict) and res.get('state') == 'running':
            return {**res, **meta}
        return res
