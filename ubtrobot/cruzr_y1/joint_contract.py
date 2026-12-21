"""Installed Y1 lift identity and conservative model/hardware limit contract.

JointControlService calls it joint-torso-lift; the factory /mc/joint_states
and avatar URDF call the same measured SI coordinate prismatic_joint.
No position offset, scale change, or URDF limit widening is applied.
"""
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

LIFT_NATIVE_ID = 'joint-torso-lift'
LIFT_MODEL_NAME = 'prismatic_joint'
LIFT_HARDWARE_LIMITS = (-.4, .43)


def model_path(config=None):
    return (os.environ.get('CRUZR_Y1_URDF_PATH') or (config or {}).get('urdf_path')
            or str(Path(__file__).with_name('resource')/'cruzr_y1.urdf'))


def lift_limits(urdf=None):
    """Fail closed for absent/invalid model; never expand its prismatic limits."""
    root = ET.fromstring(Path(model_path()).read_text() if urdf is None else urdf)
    matches = [j for j in root.findall('joint') if j.get('name') == LIFT_MODEL_NAME]
    if len(matches) != 1 or matches[0].get('type') != 'prismatic':
        raise ValueError('lift_model_joint_missing_or_not_prismatic')
    limit = matches[0].find('limit')
    if limit is None:
        raise ValueError('lift_model_limits_missing')
    low, high = float(limit.attrib['lower']), float(limit.attrib['upper'])
    if not math.isfinite(low) or not math.isfinite(high) or low >= high:
        raise ValueError('lift_model_limits_invalid')
    low, high = max(low, LIFT_HARDWARE_LIMITS[0]), min(high, LIFT_HARDWARE_LIMITS[1])
    if low >= high:
        raise ValueError('lift_model_hardware_limits_disjoint')
    return low, high


def lift_identity():
    return {'joint_id': LIFT_MODEL_NAME, 'native_joint_id': LIFT_NATIVE_ID,
            'position_scale': 1., 'position_offset_m': 0., 'units': 'm'}


ARM_JOINT_ORDER = ('shoulder-pitch', 'shoulder-roll', 'shoulder-yaw', 'elbow-roll',
                   'elbow-yaw', 'wrist-roll', 'wrist-pitch')


def arm_joint_ids(side):
    return ['joint-%s-%s' % (side, name) for name in ARM_JOINT_ORDER]


ARM_JOINT_IDS = arm_joint_ids('l') + arm_joint_ids('r')
