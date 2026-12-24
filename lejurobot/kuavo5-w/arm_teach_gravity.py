"""Read-only static arm load estimate from the expanded 5-W runtime URDF.

Assumes a stationary, level base and no load beyond the model. No motor
interface, calibration, actuator damping or controller handover is implied.
"""
from collections import defaultdict
from functools import lru_cache
import math
import xml.etree.ElementTree as ET

from kuavo_teleop.model import (ARM_NAMES, BODY_NAMES, axis_rotation, cross, dot,
                                identity, multiply, norm, rotate, rpy_matrix)

ARMS = ARM_NAMES['left'] + ARM_NAMES['right']


def _vector(element, key):
    raw = element.get(key, '0 0 0') if element is not None else '0 0 0'
    vector = [float(x) for x in raw.split()]
    if len(vector) != 3 or not all(map(math.isfinite, vector)):
        raise ValueError('invalid URDF vector')
    return vector


@lru_cache(maxsize=1)
def _model(urdf):
    # Only parse the validated runtime description, never the display skeleton.
    if (not isinstance(urdf, str) or len(urdf) > 5_000_000
            or '<!DOCTYPE' in urdf.upper() or '<!ENTITY' in urdf.upper()):
        raise ValueError('invalid runtime URDF')
    try:
        root = ET.fromstring(urdf)
    except ET.ParseError as exc:
        raise ValueError('invalid runtime URDF') from exc
    links = {link.get('name'): link for link in root.findall('link')}
    if len(links) != len(root.findall('link')):
        raise ValueError('duplicate URDF link')
    children = defaultdict(list)
    for joint in root.findall('joint'):
        parent, child = joint.find('parent'), joint.find('child')
        if (parent is None or child is None or parent.get('link') not in links
                or child.get('link') not in links):
            raise ValueError('missing URDF joint link')
        children[parent.get('link')].append((joint, child.get('link')))

    # Fixed branches can carry a gripper or camera. Include them in the
    # upstream joint moments, even if they are outside the IK tip chain.
    plan, seen, found = [], {'base_link'}, set()
    pending = [('base_link', (), ())]
    while pending:
        link, body, parents = pending.pop()
        for joint, child in children[link]:
            name, kind = joint.get('name'), joint.get('type')
            if kind != 'fixed' and name not in ARMS + BODY_NAMES and not parents:
                continue  # wheels and head
            if child in seen:
                raise ValueError('cyclic or ambiguous arm model')
            seen.add(child)
            chain, torso = parents, body
            axis = None
            if kind != 'fixed':
                if (kind != 'revolute' or name not in ARMS + BODY_NAMES or name in found
                        or joint.find('mimic') is not None):
                    raise ValueError('unsupported arm joint')
                found.add(name)
                if name in ARMS:
                    chain += (name,)
                    side = 'left' if name in ARM_NAMES['left'] else 'right'
                    if body != BODY_NAMES or chain != ARM_NAMES[side][:len(chain)]:
                        raise ValueError('unexpected arm chain')
                else:
                    torso += (name,)
                    if parents or torso != BODY_NAMES[:len(torso)]:
                        raise ValueError('unexpected body chain')
                axis = _vector(joint.find('axis'), 'xyz')
                length = norm(axis)
                if not math.isfinite(length) or length < 1e-12:
                    raise ValueError('invalid joint axis')
                axis = [a / length for a in axis]
            origin = joint.find('origin')
            mass, center = 0., None
            inertia = links[child].find('inertial')
            if chain and (inertia is not None or axis is not None):
                entry = links[child].find('inertial/mass')
                mass = float(entry.get('value', 'nan')) if entry is not None else 0.
                if not math.isfinite(mass) or mass <= 0:
                    raise ValueError(f'missing or invalid mass for {child}')
                center = _vector(inertia.find('origin'), 'xyz')
            plan.append((link, child, name, _vector(origin, 'xyz'),
                         rpy_matrix(*_vector(origin, 'rpy')), axis, chain, mass, center))
            pending.append((child, torso, chain))
    if found != set(BODY_NAMES + ARMS):
        raise ValueError('incomplete 5-W kinematic tree')
    return plan


def holding_torques(snapshot):
    """Return d(potential energy)/dq in N·m, left seven then right seven."""
    names, q = snapshot['joint_names'], snapshot['q']
    if (tuple(names[:18]) != BODY_NAMES + ARMS or len(q) != len(names)
            or not all(type(x) in (int, float) and math.isfinite(x) for x in q)):
        raise ValueError('invalid measured joint configuration')
    angles = dict(zip(names, q))
    poses = {'base_link': ([0., 0., 0.], identity())}
    axes = {}
    torque = dict.fromkeys(ARMS, 0.)
    for link, child, name, offset, rotation, axis, chain, mass, center in _model(snapshot['urdf']):
        p, r = poses[link]
        p = [x + d for x, d in zip(p, rotate(r, offset))]
        r = multiply(r, rotation)
        if axis is not None:
            axes[name] = p, rotate(r, axis)
            r = multiply(r, axis_rotation(axis, angles[name]))
        poses[child] = p, r
        if mass:
            com = [x + d for x, d in zip(p, rotate(r, center))]
            for joint in chain:
                origin, direction = axes[joint]
                lever = [a - b for a, b in zip(com, origin)]
                torque[joint] += dot(direction, cross(lever, [0., 0., mass * 9.80665]))
    if not all(map(math.isfinite, torque.values())):
        raise ValueError('non-finite gravity estimate')
    return list(torque.values())
