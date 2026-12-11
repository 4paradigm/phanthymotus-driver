"""Offline fingertip-pair optimizer. No hardware IO or collision guarantee.

Distal local points are mesh-bound estimates, not calibrated pad contacts.
This module deliberately does not enable real contact motion in servo.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                      [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyz
    return result


def rotation(axis, angle):
    a = np.asarray(axis, dtype=float)
    a /= np.linalg.norm(a)
    x, y, z = a
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    result = np.eye(4)
    result[:3, :3] = np.eye(3) + math.sin(angle)*cross + (1-math.cos(angle))*(cross@cross)
    return result


class HandKinematics:
    def __init__(self, side, calibration):
        self.calibration = calibration
        root = ET.parse(Path(__file__).with_name('calibration') / f'linkerhand_g20_{side}.urdf').getroot()
        self.edges = []
        for joint in root.findall('joint'):
            origin = joint.find('origin')
            xyz = tuple(map(float, origin.get('xyz', '0 0 0').split()))
            rpy = tuple(map(float, origin.get('rpy', '0 0 0').split()))
            axis = tuple(map(float, joint.find('axis').get('xyz').split()))
            name = joint.get('name')
            limit = joint.find('limit')
            self.edges.append((name, joint.find('parent').get('link'),
                               joint.find('child').get('link'), transform(xyz, rpy), axis,
                               float(limit.get('lower')), float(limit.get('upper'))))
        # Mesh bounding-box distal-end centers, metres. Physical contact pad
        # locations require measurement and must not be inferred as exact.
        self.tip_points = {f: np.array([-0.007957, 0, 0.022933, 1])
                           for f in ('index', 'middle', 'ring', 'pinky')}
        self.tip_points['thumb'] = np.array([-0.00014, 0, 0.030758, 1])

    def forward(self, commands):
        frames = {'hand_base_link': np.eye(4)}
        for name, parent, child, origin, axis, lower, upper in self.edges:
            entry = self.calibration.joints[name]
            angle = self.calibration.angle(name, commands[entry['motor_index']])
            # The supplied passive-joint table, rather than a second actuation,
            # supplies coupled IP/DIP angles using the same motor index.
            frames[child] = frames[parent] @ origin @ rotation(axis, angle)
        return {f: (frames[f'{f}_distal'] @ point)[:3] for f, point in self.tip_points.items()}

    def solve_pair(self, reference, finger, max_iterations=60, desired_gap_m=0.008):
        if finger not in ('index', 'middle', 'ring', 'pinky'):
            raise ValueError('unsupported fingertip pair')
        if len(reference) != 20 or any(type(v) is not int or not 0 <= v <= 255 for v in reference):
            raise ValueError('expected 20 raw integer commands')
        index = ('index', 'middle', 'ring', 'pinky').index(finger)
        variables = (0, 5, 10, 15, 6+index, 1+index, 16+index)
        x = np.asarray(reference, dtype=float)
        ref = x.copy()
        # Command intervals enforce both the active and coupled passive tables.
        allowed = {}
        for motor in variables:
            valid = []
            relevant = [e for e in self.edges if self.calibration.joints[e[0]]['motor_index'] == motor]
            for u in range(256):
                if all(lo <= self.calibration.angle(n, u) <= hi for n, _, _, _, _, lo, hi in relevant):
                    valid.append(u)
            allowed[motor] = valid
            x[motor] = min(valid, key=lambda v: abs(v-x[motor]))

        def project(values):
            result = list(reference)
            for i in variables:
                result[i] = min(allowed[i], key=lambda v: abs(v-values[i]))
            return result

        def residual(values):
            pose = self.forward(project(values))
            delta = pose['thumb']-pose[finger]
            length = float(np.linalg.norm(delta))
            contact = delta * max(0, length-desired_gap_m) / max(length, 1e-9)
            # Small posture regularizer prevents arbitrary solutions and keeps
            # the other three fingers exactly at their reference commands.
            return np.r_[contact, .00001*(values[list(variables)]-ref[list(variables)])]

        before = float(np.linalg.norm(self.forward(project(x))['thumb']-self.forward(project(x))[finger]))
        for _ in range(max_iterations):
            r = residual(x)
            columns = []
            for i in variables:
                probe = x.copy()
                minus = x.copy()
                probe[i] += 2
                minus[i] -= 2
                columns.append((residual(probe)-residual(minus))/4)
            jac = np.column_stack(columns)
            step = -np.linalg.solve(jac.T@jac + np.eye(7)*1e-7, jac.T@r)
            step = np.clip(step, -20, 20)
            best, score = x, float(r@r)
            for scale in (1, .5, .25):
                trial = x.copy()
                trial[list(variables)] += scale*step
                trial[list(variables)] = np.asarray(project(trial))[list(variables)]
                value = residual(trial)
                if float(value@value) < score:
                    best, score = trial, float(value@value)
            if np.array_equal(best, x):
                break
            x = best
        output = project(x)
        tips = self.forward(output)
        after = float(np.linalg.norm(tips['thumb']-tips[finger]))
        return {'commands': output, 'finger': finger, 'before_gap_mm': before*1000,
                'after_gap_mm': after*1000, 'desired_gap_mm': desired_gap_m*1000,
                'collision_checked': False, 'physical_contact_calibrated': False,
                'converged': after <= desired_gap_m + .002}


def select_pair(points, state, now):
    """Select a stable projected pinch with hysteresis; ambiguous pairs abstain.

    This identifies intent only. 2D overlap is not proof of physical contact.
    """
    from retarget import distance, visible
    if not visible(points, (4, 5, 17)):
        state.clear()
        return None
    scale = distance(points[5], points[17])
    if scale < 8:
        state.clear()
        return None
    pairs = sorted((distance(points[4], points[tip])/scale, finger)
                   for finger, tip in zip(('index', 'middle', 'ring', 'pinky'), (8, 12, 16, 20))
                   if visible(points, (tip,)))
    selected = state.get('selected')
    if selected:
        current = next((d for d, f in pairs if f == selected), float('inf'))
        if current < .30:
            return selected
        state.clear()
    if not pairs or pairs[0][0] > .18 or (len(pairs) > 1 and pairs[1][0]-pairs[0][0] < .06):
        state.clear()
        return None
    candidate = pairs[0][1]
    if candidate != state.get('candidate'):
        state.update(candidate=candidate, since=now, frames=1)
    else:
        state['frames'] += 1
    if state['frames'] >= 3 and now-state['since'] >= .18:
        state['selected'] = candidate
        return candidate
    return None
