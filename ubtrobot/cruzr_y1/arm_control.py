"""Customer-facing dual-arm joint angle control card for UBTECH Cruzr Y1.

Reuses Y1's BuiltinSkillPlugin / native_skills.py Motion workflow runner,
MotionGate, and confirm_motion contract. All joint limits and sagittal mirror
signs are derived from the live URDF XML (fail closed when unavailable).

Customer inputs, info.current_deg, and returned target_deg use symmetric
coordinates in degrees: left arm matches raw URDF angles; right arm equals
raw URDF angle * mirror_signs[i] so identical numbers produce mirrored motion.
Config home_pose_deg uses raw URDF angles keyed by URDF joint names.
"""
from __future__ import annotations

import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from cards import BuiltinSkillPlugin, FactoryMotionPlugin
from common.vendor_runtime import action_schema, tool
from device import _finite_number, _motion_schema, _require_confirmation, WorkerError
from joint_contract import model_path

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

DEFAULT_SPEED_DEG_S = 20.0
DEFAULT_MAX_SPEED_DEG_S = 30.0
DEFAULT_MAX_STEP_DEG = 30.0
DEFAULT_MIN_DURATION_S = 1.0
DEFAULT_MAX_DURATION_S = 20.0
DEFAULT_MAX_JOINT_AGE_S = 1.0
DEFAULT_HOLD_LIMIT_TOLERANCE_DEG = 0.5
MOVE_COMPONENTS_ACTION = 'move_components_json'
HOME_PRESET_TIMEOUT_MS = 60000

_USE_DEFAULT_URDF = object()


def _rot_x(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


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


def derive_arm_mirror_signs(joints_by_name: dict[str, ET.Element]) -> tuple[tuple[float, ...] | None, str]:
    """Derive sagittal-plane (XZ) right-arm mirror signs from URDF joint axes.

    Under reflection M = diag(1, -1, 1) (det = -1), a position p maps to
    (px, -py, pz) while an axial rotation vector a maps to det(M)*M*a =
    (-ax, +ay, -az). A matching right-arm axis takes sign +1; an opposed axis
    takes sign -1. Returns (None, reason) if symmetry cannot be proved.
    """
    try:
        left_chain = _chain_zero_pose(joints_by_name, LEFT_ARM_JOINTS)
        right_chain = _chain_zero_pose(joints_by_name, RIGHT_ARM_JOINTS)
    except ValueError as exc:
        return None, str(exc)

    if left_chain[0][0] != right_chain[0][0]:
        return None, 'arm_root_links_differ'

    signs: list[float] = []
    for idx, ((_, lp, la), (_, rp, ra)) in enumerate(zip(left_chain, right_chain)):
        pos_err = max(abs(rp[0] - lp[0]), abs(rp[1] + lp[1]), abs(rp[2] - lp[2]))
        if pos_err > 1e-3:
            return None, f'asymmetric_joint_origin:{ARM_JOINT_FIELDS[idx]}'
        expected_ra = (-la[0], la[1], -la[2])
        dot = ra[0] * expected_ra[0] + ra[1] * expected_ra[1] + ra[2] * expected_ra[2]
        if dot > 0.999:
            signs.append(1.0)
        elif dot < -0.999:
            signs.append(-1.0)
        else:
            return None, f'asymmetric_joint_axis:{ARM_JOINT_FIELDS[idx]}'
    return tuple(signs), ''


def parse_arm_urdf(urdf_source: str | None) -> tuple[dict[str, tuple[float, float]], tuple[float, ...] | None, str]:
    """Parse strict revolute joint limits and mirror signs from URDF XML.

    Fail closed: raises ValueError / ET.ParseError when the URDF is missing,
    malformed, or lacks valid limits for any of the 14 arm joints.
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

    mirror_signs, mirror_error = derive_arm_mirror_signs(joints_by_name)
    return limits_rad, mirror_signs, mirror_error


class ArmControlPlugin(BuiltinSkillPlugin):
    """Customer-facing Y1 arm joint control card backed by native Motion skills."""

    NAME = 'arm_control'
    DESCRIPTION = (
        'Y1 dual-arm joint angle control in degrees using symmetric coordinates '
        '(same value produces mirrored left/right motion). Supports single-arm, '
        'symmetric dual-arm, and 14-joint independent targets within live URDF '
        'limits, per-move step cap, and joint speed cap.'
    )
    MOTION_ACTIONS = ('move', 'move_separate', 'home')
    PRESETS = FactoryMotionPlugin.PRESETS

    def __init__(self, config, worker, gate, urdf=_USE_DEFAULT_URDF, notify=None):
        cfg = dict(config or {})
        super().__init__(cfg, worker, self.NAME, 'Motion', gate=gate, notify=notify)
        self.speed_deg_s = _finite_number(cfg.get('speed_deg_s', DEFAULT_SPEED_DEG_S), 'speed_deg_s')
        self.max_speed_deg_s = _finite_number(cfg.get('max_speed_deg_s', DEFAULT_MAX_SPEED_DEG_S), 'max_speed_deg_s')
        self.max_step_deg = _finite_number(cfg.get('max_step_deg', DEFAULT_MAX_STEP_DEG), 'max_step_deg')
        self.min_duration_s = _finite_number(cfg.get('min_duration_s', DEFAULT_MIN_DURATION_S), 'min_duration_s')
        self.max_duration_s = _finite_number(cfg.get('max_duration_s', DEFAULT_MAX_DURATION_S), 'max_duration_s')
        self.max_joint_age_s = _finite_number(cfg.get('max_joint_age_s', DEFAULT_MAX_JOINT_AGE_S), 'max_joint_age_s')
        self.hold_limit_tolerance_deg = _finite_number(
            cfg.get('hold_limit_tolerance_deg', DEFAULT_HOLD_LIMIT_TOLERANCE_DEG),
            'hold_limit_tolerance_deg',
        )
        if self.speed_deg_s <= 0 or self.max_speed_deg_s <= 0 or self.max_step_deg <= 0:
            raise ValueError('arm_control speed_deg_s, max_speed_deg_s and max_step_deg must be positive')
        if self.min_duration_s <= 0 or self.max_duration_s < self.min_duration_s:
            raise ValueError('arm_control duration bounds invalid')
        if self.max_joint_age_s <= 0:
            raise ValueError('arm_control max_joint_age_s must be positive')
        if self.hold_limit_tolerance_deg < 0:
            raise ValueError('arm_control hold_limit_tolerance_deg must not be negative')

        self._joints_subscribed = False
        self.home_pose_deg = self._parse_home_pose(cfg.get('home_pose_deg'))
        self.home_preset, self.home_preset_error = self._parse_home_preset(cfg.get('home_preset'))

        self.limits_rad: dict[str, tuple[float, float]] = {}
        self.mirror_signs: tuple[float, ...] | None = None
        self.mirror_error = ''
        self.urdf_error = ''
        try:
            source = Path(model_path()).read_text(encoding='utf-8') if urdf is _USE_DEFAULT_URDF else urdf
            self.limits_rad, self.mirror_signs, self.mirror_error = parse_arm_urdf(source)
        except (OSError, ValueError, KeyError, ET.ParseError) as exc:
            self.urdf_error = str(exc)

    @staticmethod
    def _parse_home_pose(raw):
        if raw is None:
            return None
        if not isinstance(raw, dict) or not raw:
            raise ValueError('home_pose_deg must be a non-empty mapping of joint names to degrees')
        parsed = {}
        for name, value in raw.items():
            if name not in ALL_ARM_JOINTS:
                raise ValueError(f'home_pose_deg_unknown_joint:{name}')
            parsed[name] = _finite_number(value, f'home_pose_deg.{name}')
        return parsed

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
        if arm_side == 'left':
            return 1.0
        if self.mirror_signs is None:
            raise ValueError('arm_mirror_unavailable:' + (self.mirror_error or 'unknown'))
        return self.mirror_signs[index]

    def _symmetric_limits_deg(self, arm_side: str, index: int) -> tuple[float | None, float | None]:
        names = LEFT_ARM_JOINTS if arm_side == 'left' else RIGHT_ARM_JOINTS
        bounds = self.limits_rad.get(names[index])
        if bounds is None:
            return (None, None)
        if arm_side == 'right' and self.mirror_signs is None:
            return (None, None)
        sign = 1.0 if arm_side == 'left' else self.mirror_signs[index]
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

    def _to_symmetric_deg_map(
        self,
        raw_by_joint: dict[str, float],
        sides: tuple[str, ...] = ('left', 'right'),
    ) -> dict[str, float]:
        out: dict[str, float] = {}
        if 'left' in sides:
            for name, field in zip(LEFT_ARM_JOINTS, ARM_JOINT_FIELDS):
                if name in raw_by_joint:
                    out[f'l_{field}'] = round(math.degrees(raw_by_joint[name]), 2)
        if 'right' in sides and self.mirror_signs is not None:
            for idx, (name, field) in enumerate(zip(RIGHT_ARM_JOINTS, ARM_JOINT_FIELDS)):
                if name in raw_by_joint:
                    out[f'r_{field}'] = round(math.degrees(raw_by_joint[name]) * self.mirror_signs[idx], 2)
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
            side_word = 'Left' if arm_side == 'left' else 'Right'
            if low is None or high is None:
                reason = 'mirror unverified' if (arm_side == 'right' and self.limits_rad and self.mirror_signs is None) else 'URDF not loaded'
                return {
                    'type': 'number',
                    'title': f'{side_word} {meaning.lower()} (deg)',
                    'description': f'{side_word} {meaning.lower()}, deg. Unavailable ({reason}).',
                }
            return {
                'type': 'number',
                'title': f'{side_word} {meaning.lower()} (deg)',
                'description': f'{side_word} {meaning.lower()}, deg. Range {fmt_range((low, high))}. Empty keeps the current angle.',
                'minimum': math.ceil(low * 1000.0) / 1000.0,
                'maximum': math.floor(high * 1000.0) / 1000.0,
            }

        def shared_prop(index: int) -> dict:
            meaning = ARM_JOINT_DESCRIPTIONS[index]
            left = self._symmetric_limits_deg('left', index)
            right = self._symmetric_limits_deg('right', index)
            if left[0] is None:
                return {
                    'type': 'number',
                    'title': f'{meaning} (deg)',
                    'description': f'{meaning}, deg. Range unavailable (URDF not loaded).',
                }
            if right[0] is None:
                return {
                    'type': 'number',
                    'title': f'{meaning} (deg)',
                    'description': f'{meaning}, deg. Range {fmt_range(left)} (left only; right/both unavailable). Empty keeps the current angle.',
                    'minimum': math.ceil(left[0] * 1000.0) / 1000.0,
                    'maximum': math.floor(left[1] * 1000.0) / 1000.0,
                }
            if abs(left[0] - right[0]) < 0.05 and abs(left[1] - right[1]) < 0.05:
                range_desc = f'Range {fmt_range(left)}'
            else:
                range_desc = f'Range L {fmt_range(left)}, R {fmt_range(right)}'
            bounds = (*left, *right)
            return {
                'type': 'number',
                'title': f'{meaning} (deg)',
                'description': f'{meaning}, deg. {range_desc}. Empty keeps the current angle.',
                'minimum': math.ceil(min(bounds) * 1000.0) / 1000.0,
                'maximum': math.floor(max(bounds) * 1000.0) / 1000.0,
            }

        shared_fields = {field: shared_prop(i) for i, field in enumerate(ARM_JOINT_FIELDS)}
        separate_fields = {
            **{f'l_{field}': separate_prop('left', i) for i, field in enumerate(ARM_JOINT_FIELDS)},
            **{f'r_{field}': separate_prop('right', i) for i, field in enumerate(ARM_JOINT_FIELDS)},
        }

        side_enum = ['left', 'right', 'both'] if self.mirror_signs is not None else ['left']
        side_desc = (
            'Arm selection: left, right, or mirrored both (symmetric coordinates).'
            if self.mirror_signs is not None
            else 'Arm selection: left only (right and both unavailable because URDF mirror symmetry could not be derived).'
        )
        properties = {
            'side': {
                'type': 'string',
                'title': 'Arm side',
                'enum': side_enum,
                'default': 'left',
                'description': side_desc,
            },
            **shared_fields,
            **separate_fields,
            'duration_s': {
                'type': 'number',
                'title': 'Duration (s)',
                'minimum': self.min_duration_s,
                'maximum': self.max_duration_s,
                'description': (
                    f'Motion duration, s. Range [{self.min_duration_s:g}, {self.max_duration_s:g}]. '
                    f'Defaults to {self.speed_deg_s:g} deg/s; lengthened to stay at or below {self.max_speed_deg_s:g} deg/s.'
                ),
            },
        }
        actions = {
            'start': ([], 'Subscribe to joint feedback and check URDF limit readiness.'),
            'info': ([], 'Read current joint angles (symmetric deg), limits, configuration, and latest workflow status.'),
            'move': (['side', *shared_fields, 'duration_s'],
                     'Move left, right, or mirrored both arms using symmetric target angles (deg); empty joints hold current angle.'),
            'move_separate': ([*separate_fields, 'duration_s'],
                              'Move left and right arms independently using symmetric target angles (deg); empty joints hold current angle.'),
            'home': (['side'] if self.home_pose_deg is not None else [],
                     'Move to the configured home posture; rejected if home is not configured.'),
            'stop': ([], 'Stop the active arm workflow and release joint subscription.'),
            'cancel': ([], 'Cancel the active arm workflow.'),
            'action_status': ([], 'Query the active or latest arm workflow status.'),
        }
        schema = action_schema(actions, properties)
        _motion_schema(schema, self.MOTION_ACTIONS)
        completion_timeout = max(int(math.ceil(self.max_duration_s)) + 15, HOME_PRESET_TIMEOUT_MS // 1000 + 15)
        schema.update({
            'x-resource': ['arm_l', 'arm_r'],
            'x-is-dangerous': True,
            'x-completion': {'actions': list(self.MOTION_ACTIONS), 'timeout': completion_timeout},
            'x-hooks': {'on_interrupt_motion': {'action': 'cancel'}, 'on_interrupt_all': {'action': 'cancel'}},
        })
        return tool(self.NAME, 'actuator', self.DESCRIPTION, schema)

    def _read_current_joints(self, required_names: tuple[str, ...] = ALL_ARM_JOINTS) -> dict[str, float]:
        raw = self.worker.call('joints.latest')
        if not isinstance(raw, dict):
            raise RuntimeError('joints_feedback_invalid')
        source_state = raw.get('source_state')
        if source_state in ('loading', 'stale', 'error', 'unavailable'):
            raise RuntimeError(f'joints_feedback_{source_state}')

        age_s = None
        transport = raw.get('transport')
        if isinstance(transport, dict) and transport.get('receive_age_s') is not None:
            age_s = _finite_number(transport['receive_age_s'], 'transport.receive_age_s')
        elif raw.get('age_s') is not None:
            age_s = _finite_number(raw['age_s'], 'age_s')
        else:
            timing = raw.get('timing')
            receipt_ns = timing.get('receipt_stamp_ns') if isinstance(timing, dict) else None
            if type(receipt_ns) is int and receipt_ns > 0:
                age_s = (time.time_ns() - receipt_ns) / 1_000_000_000.0
        if age_s is None:
            raise RuntimeError('joints_feedback_freshness_unknown')
        if age_s < -1.0 or age_s > self.max_joint_age_s:
            raise RuntimeError(f'joints_feedback_stale: age={age_s:.3f}s > {self.max_joint_age_s:g}s')

        states = raw.get('states')
        if not isinstance(states, list):
            raise RuntimeError('joints_feedback_states_missing')
        positions: dict[str, float] = {}
        for item in states:
            if not isinstance(item, dict):
                continue
            name = item.get('joint_id')
            pos = item.get('position')
            if isinstance(name, str) and not isinstance(pos, bool) and isinstance(pos, (int, float)) and math.isfinite(pos):
                positions[name] = float(pos)

        missing = [name for name in required_names if name not in positions]
        if missing:
            raise RuntimeError('joints_feedback_missing:' + ','.join(missing))
        return positions

    def _validate_arm_target(
        self,
        arm_side: str,
        names: tuple[str, ...],
        values: list[float],
        commanded: set[str],
        *,
        use_symmetric_labels: bool = True,
    ) -> list[float]:
        hold_tol = math.radians(self.hold_limit_tolerance_deg)
        prefix = 'l' if arm_side == 'left' else 'r'
        out: list[float] = []
        for idx, (name, value) in enumerate(zip(names, values)):
            low, high = self.limits_rad[name]
            if use_symmetric_labels:
                label = f'{prefix}_{ARM_JOINT_FIELDS[idx]}'
                sign = 1.0 if arm_side == 'left' else self._arm_sign('right', idx)
                disp_lo, disp_hi = sorted((math.degrees(low) * sign, math.degrees(high) * sign))
                disp_val = math.degrees(value) * sign
            else:
                label = name
                disp_lo, disp_hi = math.degrees(low), math.degrees(high)
                disp_val = math.degrees(value)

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

    def _check_max_step(
        self,
        arm_side: str,
        names: tuple[str, ...],
        values: list[float],
        current: dict[str, float],
        commanded: set[str],
        *,
        use_symmetric_labels: bool = True,
    ) -> None:
        prefix = 'l' if arm_side == 'left' else 'r'
        for idx, (name, value) in enumerate(zip(names, values)):
            if name not in commanded:
                continue
            step_deg = abs(math.degrees(value - current[name]))
            if step_deg > self.max_step_deg + 1e-9:
                if use_symmetric_labels:
                    label = f'{prefix}_{ARM_JOINT_FIELDS[idx]}'
                    sign = 1.0 if arm_side == 'left' else self._arm_sign('right', idx)
                    target_deg = math.degrees(value) * sign
                else:
                    label = name
                    target_deg = math.degrees(value)
                raise ValueError(
                    f'{label}: target {target_deg:.1f} deg needs a {step_deg:.1f} deg step, '
                    f'above max_step_deg {self.max_step_deg:g}'
                )

    def _compute_duration(self, selected: list[tuple[tuple[str, ...], list[float]]], current: dict[str, float], requested_raw):
        distance_rad = max(
            abs(target - current[name])
            for names, values in selected
            for name, target in zip(names, values)
        )
        requested = None
        if requested_raw is None:
            est = max(self.min_duration_s, distance_rad / math.radians(self.speed_deg_s))
            duration = min(self.max_duration_s, est)
        else:
            requested = duration = _finite_number(requested_raw, 'duration_s')
            if not self.min_duration_s <= duration <= self.max_duration_s:
                raise ValueError(f'duration_s must be in [{self.min_duration_s:g}, {self.max_duration_s:g}]')

        min_safe = distance_rad / math.radians(self.max_speed_deg_s)
        duration = max(duration, min_safe)
        if duration > self.max_duration_s:
            raise ValueError(
                f'moving {math.degrees(distance_rad):.1f} deg at <= {self.max_speed_deg_s:g} deg/s '
                f'needs {duration:.2f} s, exceeding max_duration_s {self.max_duration_s:g}'
            )
        return duration, requested

    def _build_joint_instruction(self, side: str, targets: dict[str, list[float]], duration_s: float) -> dict:
        if side == 'left':
            components = ['left_arm']
            goal = targets['left']
        elif side == 'right':
            components = ['right_arm']
            goal = targets['right']
        else:
            components = ['left_arm', 'right_arm']
            goal = targets['left'] + targets['right']
        return {
            'actionId': MOVE_COMPONENTS_ACTION,
            'args': {
                'component_names': components,
                'mode': 1,
                'goals': [goal],
                'durations': [duration_s],
            },
            'completionTimeoutMs': int(math.ceil((duration_s + 15.0) * 1000)),
        }

    def _target_deg_from_targets(self, targets: dict[str, list[float]]) -> dict[str, float]:
        raw: dict[str, float] = {}
        sides: list[str] = []
        if 'left' in targets:
            sides.append('left')
            for name, val in zip(LEFT_ARM_JOINTS, targets['left']):
                raw[name] = val
        if 'right' in targets:
            sides.append('right')
            for name, val in zip(RIGHT_ARM_JOINTS, targets['right']):
                raw[name] = val
        return self._to_symmetric_deg_map(raw, tuple(sides))

    def _plan_motion(self, action: str, args: dict) -> tuple[dict, dict]:
        if self.urdf_error or not self.limits_rad:
            raise RuntimeError('arm_urdf_limits_unavailable:' + (self.urdf_error or 'missing'))

        with self.lock:
            if self.active:
                raise ValueError('skill_action_active')
        if self.gate:
            with self.gate.lock:
                if self.gate.owner is not None:
                    raise ValueError('base_busy:' + self.gate.owner)

        if action == 'home':
            if self.home_pose_deg is not None:
                side = args.get('side', 'both')
                if side not in ('left', 'right', 'both'):
                    raise ValueError('side must be left, right, or both')
                if side in ('right', 'both') and self.mirror_signs is None:
                    raise ValueError('arm_mirror_unavailable:' + (self.mirror_error or 'unknown'))
                required = (
                    LEFT_ARM_JOINTS if side == 'left'
                    else RIGHT_ARM_JOINTS if side == 'right'
                    else ALL_ARM_JOINTS
                )
                current = self._read_current_joints(required)
                targets: dict[str, list[float]] = {}
                selected: list[tuple[tuple[str, ...], list[float]]] = []
                for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)):
                    if side not in (arm_side, 'both'):
                        continue
                    commanded = {n for n in names if n in self.home_pose_deg}
                    if not commanded:
                        raise ValueError(f'home_pose_deg_missing_{arm_side}_joints')
                    raw_values = [
                        math.radians(self.home_pose_deg[n]) if n in commanded else current[n]
                        for n in names
                    ]
                    validated = self._validate_arm_target(
                        arm_side, names, raw_values, commanded, use_symmetric_labels=False
                    )
                    self._check_max_step(
                        arm_side, names, validated, current, commanded, use_symmetric_labels=False
                    )
                    targets[arm_side] = validated
                    selected.append((names, validated))
                duration, requested = self._compute_duration(selected, current, args.get('duration_s'))
                instruction = self._build_joint_instruction(side, targets, duration)
                meta = {
                    'action': 'home',
                    'side': side,
                    'duration_s': duration,
                    'target_deg': self._target_deg_from_targets(targets),
                }
                if requested is not None and duration > requested:
                    meta['requested_duration_s'] = requested
                    meta['note'] = f'duration lengthened to keep every joint <= {self.max_speed_deg_s:g} deg/s'
                return instruction, meta

            if self.home_preset_error:
                raise ValueError(self.home_preset_error)
            if not self.home_preset:
                raise ValueError('arm_control_home_not_configured')
            side = args.get('side', 'both')
            if side != 'both':
                raise ValueError('home_preset_requires_side_both')
            self._read_current_joints(ALL_ARM_JOINTS)
            instruction = {
                'actionId': 'avatar/' + self.home_preset,
                'args': {},
                'completionTimeoutMs': HOME_PRESET_TIMEOUT_MS,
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
            if side in ('right', 'both') and self.mirror_signs is None:
                raise ValueError('arm_mirror_unavailable:' + (self.mirror_error or 'unknown'))
            shared_updates: dict[int, float] = {}
            for idx, field in enumerate(ARM_JOINT_FIELDS):
                if args.get(field) is not None:
                    shared_updates[idx] = _finite_number(args[field], field)
            if not shared_updates:
                raise ValueError('at_least_one_arm_joint_required')

            required = (
                LEFT_ARM_JOINTS if side == 'left'
                else RIGHT_ARM_JOINTS if side == 'right'
                else ALL_ARM_JOINTS
            )
            current = self._read_current_joints(required)
            targets = {}
            selected = []
            for arm_side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)):
                if side not in (arm_side, 'both'):
                    continue
                updates = {
                    names[idx]: math.radians(deg_val * self._arm_sign(arm_side, idx))
                    for idx, deg_val in shared_updates.items()
                }
                raw_values = [updates.get(n, current[n]) for n in names]
                commanded = set(updates)
                validated = self._validate_arm_target(arm_side, names, raw_values, commanded)
                self._check_max_step(arm_side, names, validated, current, commanded)
                targets[arm_side] = validated
                selected.append((names, validated))

            duration, requested = self._compute_duration(selected, current, args.get('duration_s'))
            instruction = self._build_joint_instruction(side, targets, duration)
            meta = {
                'action': 'move',
                'side': side,
                'duration_s': duration,
                'target_deg': self._target_deg_from_targets(targets),
            }
            if requested is not None and duration > requested:
                meta['requested_duration_s'] = requested
                meta['note'] = f'duration lengthened to keep every joint <= {self.max_speed_deg_s:g} deg/s'
            return instruction, meta

        # action == 'move_separate'
        left_updates: dict[str, float] = {}
        right_updates: dict[str, float] = {}
        for idx, field in enumerate(ARM_JOINT_FIELDS):
            l_key, r_key = f'l_{field}', f'r_{field}'
            if args.get(l_key) is not None:
                left_updates[LEFT_ARM_JOINTS[idx]] = math.radians(_finite_number(args[l_key], l_key))
            if args.get(r_key) is not None:
                if self.mirror_signs is None:
                    raise ValueError('arm_mirror_unavailable:' + (self.mirror_error or 'unknown'))
                right_updates[RIGHT_ARM_JOINTS[idx]] = math.radians(
                    _finite_number(args[r_key], r_key) * self.mirror_signs[idx]
                )
        if not left_updates and not right_updates:
            raise ValueError('at_least_one_arm_joint_required')

        if self.mirror_signs is None:
            current = self._read_current_joints(LEFT_ARM_JOINTS)
            left_raw = [left_updates.get(n, current[n]) for n in LEFT_ARM_JOINTS]
            left_cmd = set(left_updates)
            left_val = self._validate_arm_target('left', LEFT_ARM_JOINTS, left_raw, left_cmd)
            self._check_max_step('left', LEFT_ARM_JOINTS, left_val, current, left_cmd)
            targets = {'left': left_val}
            selected = [(LEFT_ARM_JOINTS, left_val)]
            duration, requested = self._compute_duration(selected, current, args.get('duration_s'))
            instruction = self._build_joint_instruction('left', targets, duration)
            side_out = 'left'
        else:
            current = self._read_current_joints(ALL_ARM_JOINTS)
            left_raw = [left_updates.get(n, current[n]) for n in LEFT_ARM_JOINTS]
            right_raw = [right_updates.get(n, current[n]) for n in RIGHT_ARM_JOINTS]
            left_cmd, right_cmd = set(left_updates), set(right_updates)
            left_val = self._validate_arm_target('left', LEFT_ARM_JOINTS, left_raw, left_cmd)
            right_val = self._validate_arm_target('right', RIGHT_ARM_JOINTS, right_raw, right_cmd)
            self._check_max_step('left', LEFT_ARM_JOINTS, left_val, current, left_cmd)
            self._check_max_step('right', RIGHT_ARM_JOINTS, right_val, current, right_cmd)
            targets = {'left': left_val, 'right': right_val}
            selected = [(LEFT_ARM_JOINTS, left_val), (RIGHT_ARM_JOINTS, right_val)]
            duration, requested = self._compute_duration(selected, current, args.get('duration_s'))
            instruction = self._build_joint_instruction('both', targets, duration)
            side_out = 'both'

        meta = {
            'action': 'move_separate',
            'side': side_out,
            'duration_s': duration,
            'target_deg': self._target_deg_from_targets(targets),
        }
        if requested is not None and duration > requested:
            meta['requested_duration_s'] = requested
            meta['note'] = f'duration lengthened to keep every joint <= {self.max_speed_deg_s:g} deg/s'
        return instruction, meta

    def dispatch(self, action, args):
        args = args or {}
        if action in ('cancel', 'action_status'):
            return super().dispatch(action, args)

        if action == 'stop':
            result = super().dispatch('stop', args)
            with self.lock:
                subscribed = self._joints_subscribed
            if subscribed:
                try:
                    self.worker.call('joints.stop', owner=self.NAME)
                except (ValueError, RuntimeError, WorkerError) as exc:
                    if isinstance(result, dict) and result.get('state') == 'error':
                        return result
                    return {'state': 'error', 'error': str(exc), 'physical_state': 'subscription_stop_unconfirmed'}
                with self.lock:
                    self._joints_subscribed = False
            return result

        if action == 'start':
            if self.urdf_error or not self.limits_rad:
                return {'state': 'error', 'error': 'arm_urdf_limits_unavailable:' + (self.urdf_error or 'missing')}
            try:
                self.worker.call('joints.start', owner=self.NAME)
            except (ValueError, RuntimeError, WorkerError) as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                self._joints_subscribed = True
            joints_ready = False
            joints_error = ''
            try:
                self._read_current_joints(ALL_ARM_JOINTS)
                joints_ready = True
            except (ValueError, RuntimeError, WorkerError) as exc:
                joints_error = str(exc)
            out = {
                'state': 'ready',
                'limits_loaded': True,
                'mirror_supported': self.mirror_signs is not None,
                'home_configured': bool(self.home_pose_deg or self.home_preset),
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
                current = self._read_current_joints(ALL_ARM_JOINTS)
                joints_fresh = True
                sides = ('left', 'right') if self.mirror_signs is not None else ('left',)
                current_deg = self._to_symmetric_deg_map(current, sides)
            except (ValueError, RuntimeError, WorkerError) as exc:
                joints_error = str(exc)
            out = {
                'state': 'running' if active else ('ready' if (self.limits_rad and joints_fresh) else 'unavailable'),
                'active': active,
                'latest': latest,
                'limits_loaded': bool(self.limits_rad),
                'limits_deg': self.schema_joint_limits_deg(),
                'mirror_supported': self.mirror_signs is not None,
                'mirror_signs': list(self.mirror_signs) if self.mirror_signs is not None else None,
                'joints_fresh': joints_fresh,
                'current_deg': current_deg,
                'speed_deg_s': self.speed_deg_s,
                'max_speed_deg_s': self.max_speed_deg_s,
                'max_step_deg': self.max_step_deg,
                'max_duration_s': self.max_duration_s,
                'home_mode': ('pose' if self.home_pose_deg else 'preset' if self.home_preset else 'unconfigured'),
                'home_preset': self.home_preset,
            }
            if self.urdf_error:
                out['urdf_error'] = self.urdf_error
            if self.mirror_error:
                out['mirror_error'] = self.mirror_error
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