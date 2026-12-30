"""Offline unit tests for UBTECH Cruzr Y1 arm_control card."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import re
import threading
import time
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import yaml

from arm_collision import MARGIN_M
from arm_control import (
    ALL_ARM_JOINTS,
    ARM_JOINT_FIELDS,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    ArmControlPlugin,
    parse_arm_urdf,
    _mat_mul,
    _mat_vec,
    _rpy_matrix,
)
from canvas_lifecycle import CanvasCard
from cards import FactoryMotionPlugin, MotionGate
from common.vendor_runtime import DriverBundle
from device import WorkerError, build_plugins

MIRROR_SIGNS = (-1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0)


def _axis_angle_rot(axis, theta):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _arm_fk(urdf_text: str, joint_names: tuple[str, ...], qs: list[float]):
    root = ET.fromstring(urdf_text)
    joints = {j.attrib['name']: j for j in root.findall('joint')}
    rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    pos = (0.0, 0.0, 0.0)
    points = []
    for name, q in zip(joint_names, qs):
        elem = joints[name]
        origin = elem.find('origin')
        xyz = tuple(float(v) for v in origin.attrib['xyz'].split())
        rpy = tuple(float(v) for v in origin.attrib['rpy'].split())
        axis = tuple(float(v) for v in elem.find('axis').attrib['xyz'].split())
        offset = _mat_vec(rot, xyz)
        pos = (pos[0] + offset[0], pos[1] + offset[1], pos[2] + offset[2])
        rot = _mat_mul(rot, _rpy_matrix(*rpy))
        points.append(pos)
        rot = _mat_mul(rot, _axis_angle_rot(axis, q))
    return points, pos


class FakeArmWorker:
    def __init__(self, positions_rad: dict[str, float] | None = None, *, receive_age_s: float = 0.05, hold_running: bool = False):
        base = {name: 0.0 for name in (*ALL_ARM_JOINTS, 'prismatic_joint')}
        if positions_rad:
            base.update(positions_rad)
        self.positions = base
        self.receive_age_s = receive_age_s
        self.velocities: dict[str, float] = {}
        self.joint_reply_override = None
        self.hold_running = hold_running
        self.started_event = threading.Event()
        self.release_event = threading.Event()
        self.calls: list[tuple[str, dict]] = []
        self.states: dict[str, str] = {}
        self.joint_owners: set[str] = set()
        self.lock = threading.Lock()

    def call(self, method: str, **params):
        with self.lock:
            self.calls.append((method, copy.deepcopy(params)))
        if method == 'joints.start':
            self.joint_owners.add(params.get('owner') or 'default')
            return {'streams': ['color'], 'read_only': True}
        if method == 'joints.stop':
            self.joint_owners.discard(params.get('owner') or 'default')
            return {'state': 'running' if self.joint_owners else 'idle', 'read_only': True}
        if method == 'joints.latest':
            if isinstance(self.joint_reply_override, Exception):
                raise self.joint_reply_override
            if self.joint_reply_override is not None:
                return copy.deepcopy(self.joint_reply_override)
            return {
                'states': [{'joint_id': k, 'position': v, 'velocity': self.velocities.get(k, 0.0)}
                           for k, v in self.positions.items()],
                'transport': {'receive_age_s': self.receive_age_s},
                'timing': {'receipt_stamp_ns': time.time_ns()},
            }
        if method == 'skills.start':
            aid = params['action_id']
            with self.lock:
                self.states[aid] = 'running' if self.hold_running else 'succeeded'
            self.started_event.set()
            return {'action_id': aid, 'state': 'running'}
        if method == 'skills.status':
            aid = params['action_id']
            with self.lock:
                st = self.states.get(aid, 'failed')
                if st == 'running' and self.release_event.is_set():
                    st = self.states[aid] = 'succeeded'
            return {'action_id': aid, 'state': st}
        if method == 'skills.stop':
            aid = params['action_id']
            with self.lock:
                self.states[aid] = 'stopped'
            return {'action_id': aid, 'state': 'stopped', 'accepted': True}
        raise AssertionError(f'unexpected worker method: {method}')


def _move_args(worker, side='', **deg):
    """move arguments: named symmetric degrees, every other joint of a named arm at its fed-back angle.

    Plain joint names apply to `side` (left, right or both); l_* / r_* name one arm.
    """
    args = {'confirm_motion': True}
    for arm, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)):
        chosen = {f: deg[k] for f in ARM_JOINT_FIELDS
                  for k in ((f,) if side in (arm, 'both') else ()) + (f'{arm[0]}_{f}',) if k in deg}
        if chosen:
            signs = (1.0,) * 7 if arm == 'left' else MIRROR_SIGNS
            args[f'{arm}_positions'] = [
                chosen.get(f, math.degrees(worker.positions[n]) * s) for f, n, s in zip(ARM_JOINT_FIELDS, names, signs)]
    return args


class ArmControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(__file__).resolve().parents[1]
        cls.urdf_text = (cls.root / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')

    def _make_card(self, cfg=None, worker=None, gate=None, urdf=None):
        worker = worker or FakeArmWorker()
        gate = gate or MotionGate()
        events = []
        done = threading.Event()

        def notify(action_id, status, result, tool_name):
            events.append((action_id, status, result, tool_name))
            done.set()

        card = ArmControlPlugin(
            cfg if cfg is not None else {'home_preset': 'avatar_downward'},
            worker,
            gate,
            urdf=self.urdf_text if urdf is None else urdf,
            notify=notify,
        )
        return card, worker, gate, events, done

    def test_schema_contract_english_only_and_symmetric_ranges(self):
        config = yaml.safe_load((self.root / 'config.yaml').read_text(encoding='utf-8'))
        manifest = yaml.safe_load((self.root / 'driver.yaml').read_text(encoding='utf-8'))
        self.assertIs(True, config['plugins']['arm_control']['enabled'])
        self.assertIs(ArmControlPlugin.PRESETS, FactoryMotionPlugin.PRESETS)
        self.assertIn('arm_control', [c['name'] for c in manifest['cards']])
        self.assertIn('arm_control', [p.get_tool()['name'] for p in build_plugins(config, 'test', None)])

        config['plugins']['arm_control']['enabled'] = False
        self.assertNotIn('arm_control', [p.get_tool()['name'] for p in build_plugins(config, 'test', None)])

        card, _, _, _, _ = self._make_card()
        defn = card.get_tool()
        self.assertIsNone(re.search(r'[\u4e00-\u9fff]', json.dumps(defn, ensure_ascii=False)))
        self.assertEqual('arm_control', defn['name'])
        self.assertEqual('actuator', defn['type'])
        schema = defn['inputSchema']
        self.assertEqual(['arm_l', 'arm_r'], schema['x-resource'])
        self.assertIs(True, schema['x-is-dangerous'])
        # cancel does not stop a move in progress, so it must not back the interrupt hooks.
        self.assertNotIn('x-hooks', schema)
        self.assertEqual(['move', 'home'], schema['x-completion']['actions'])
        self.assertEqual(['start', 'info', 'move', 'home', 'stop', 'cancel'], schema['properties']['action']['enum'])
        self.assertEqual({'action', 'left_positions', 'right_positions', 'confirm_motion'}, set(schema['properties']))
        self.assertEqual(['left_positions', 'right_positions', 'confirm_motion'], schema['x-action-params']['move']['params'])

        # The joint order comes first: the canvas shows only the start of a description.
        order = 'arm, 7 absolute deg: [shoulder_pitch, shoulder_roll, shoulder_yaw, elbow_roll, elbow_yaw, wrist_roll, wrist_pitch]. '
        for side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)):
            prop = schema['properties'][f'{side}_positions']
            self.assertEqual(('array', {'type': 'number'}, 7, 7), (prop['type'], prop['items'], prop['minItems'], prop['maxItems']))
            self.assertTrue(prop['description'].startswith(f'{side.capitalize()} {order}'), prop['description'])
            # R_shoulder_yaw raw [-172, 142] * (-1) => symmetric [-142, 172], matching left.
            self.assertIn('backward at 90. range [-142.0, 172.0]; ', prop['description'])
            self.assertTrue(prop['description'].endswith('wrist_pitch: Wrist up/down. range [-84.0, 84.0].'), prop['description'])
            # Every printed end of range is accepted as a target.
            ranges = re.findall(r'range \[(-?[\d.]+), (-?[\d.]+)\]', prop['description'])
            self.assertEqual(7, len(ranges))
            for end in zip(*ranges):
                self.assertEqual(7, len(card._arm_target(side, names, [float(v) for v in end])))

        confirm_prop = schema['properties']['confirm_motion']
        self.assertEqual('boolean', confirm_prop['type'])
        self.assertNotIn('default', confirm_prop)
        for act in ('move', 'home'):
            self.assertIn('confirm_motion', schema['x-action-params'][act]['params'])
            self.assertIn('confirm_motion', schema['x-action-params'][act]['required'])
        for act in ('start', 'info', 'stop', 'cancel'):
            self.assertNotIn('confirm_motion', schema['x-action-params'][act]['params'])

    def test_urdf_mirror_signs_match_3d_sagittal_fk(self):
        limits, signs, _ = parse_arm_urdf(self.urdf_text)
        self.assertEqual((-1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0), signs)
        self.assertEqual(14, len(limits))

        sample_q = [0.45, -0.8, 0.6, -0.75, 0.35, -0.25, 0.4]
        mirrored_q = [q * s for q, s in zip(sample_q, signs)]
        left_pts, left_eef = _arm_fk(self.urdf_text, LEFT_ARM_JOINTS, sample_q)
        right_pts, right_eef = _arm_fk(self.urdf_text, RIGHT_ARM_JOINTS, mirrored_q)
        for lp, rp in zip(left_pts, right_pts):
            self.assertAlmostEqual(lp[0], rp[0], places=4)
            self.assertAlmostEqual(lp[1], -rp[1], places=4)
            self.assertAlmostEqual(lp[2], rp[2], places=4)
        self.assertAlmostEqual(left_eef[0], right_eef[0], places=4)
        self.assertAlmostEqual(left_eef[1], -right_eef[1], places=4)
        self.assertAlmostEqual(left_eef[2], right_eef[2], places=4)

    def test_missing_or_invalid_urdf_fails_closed(self):
        root = ET.fromstring(self.urdf_text)
        next(j for j in root.findall('joint') if j.get('name') == 'R_shoulder_pitch_joint').find('axis').set('xyz', '1 1 0')
        asymmetric = ET.tostring(root, encoding='unicode')
        no_lift = self.urdf_text.replace('name="prismatic_joint"', 'name="other_joint"')
        other_arm = self._urdf_with_longer_upper_arm(0.004)
        for bad_urdf in (None, '', '<robot/>', '<not-xml', asymmetric, no_lift, other_arm,
                         '<robot><joint name="L_shoulder_pitch_joint" type="fixed"/></robot>'):
            with self.subTest(bad_urdf=bad_urdf):
                worker, gate = FakeArmWorker(), MotionGate()
                card = ArmControlPlugin({'home_preset': 'avatar_downward'}, worker, gate, urdf=bad_urdf)
                self.assertTrue(card.urdf_error)
                self.assertEqual({}, card.limits_rad)
                self.assertIn('range unavailable', card.get_tool()['inputSchema']['properties']['left_positions']['description'])

                self.assertEqual('error', card.dispatch('start', {})['state'])
                info = card.dispatch('info', {})
                self.assertEqual('unavailable', info['state'])
                self.assertIsNone(info['current_deg'])
                for action, payload in (
                    ('move', {'left_positions': [0.0] * 7, 'confirm_motion': True}),
                    ('home', {'confirm_motion': True}),
                ):
                    res = card.dispatch(action, payload)
                    self.assertEqual('error', res['state'])
                    self.assertIn('arm_urdf_limits_unavailable', res['error'])
                self.assertEqual([], worker.calls)
                self.assertIsNone(gate.owner)

    def _urdf_with_longer_upper_arm(self, extra):
        """Both elbows moved outward along the arm by the same length, so the arms stay mirrored."""
        root = ET.fromstring(self.urdf_text)
        for joint in root.findall('joint'):
            if joint.get('name') in ('L_elbow_roll_joint', 'R_elbow_roll_joint'):
                origin = joint.find('origin')
                xyz = [float(v) for v in origin.get('xyz').split()]
                length = math.sqrt(sum(v * v for v in xyz))
                origin.set('xyz', ' '.join(str(v * (1 + extra / length)) for v in xyz))
        return ET.tostring(root, encoding='unicode')

    def test_urdf_must_match_the_arm_the_collision_shapes_were_fitted_to(self):
        with self.assertRaisesRegex(ValueError, 'arm_urdf_does_not_match_collision_shapes:arm joint 4'):
            parse_arm_urdf(self._urdf_with_longer_upper_arm(0.004))
        parse_arm_urdf(self._urdf_with_longer_upper_arm(0.002))

    def test_limit_rejection_uses_customer_field_names_and_symmetric_angles(self):
        card, worker, gate, _, _ = self._make_card()
        # L_shoulder_roll_joint upper limit is ~4.0 deg.
        for deg, error in (
            ({'l_shoulder_roll': 10.0}, 'left_positions shoulder_roll: target 10.00 deg is outside URDF limit'),
            ({'l_shoulder_yaw': -150.0}, 'left_positions shoulder_yaw: target -150.00'),
            # Right shoulder_yaw in symmetric coords is ALSO [-142, 172]; -150 deg fails (raw +150 > +142).
            ({'r_shoulder_yaw': -150.0}, 'right_positions shoulder_yaw: target -150.00 deg is outside URDF limit [-142.'),
        ):
            with self.subTest(deg=deg):
                res = card.dispatch('move', _move_args(worker, **deg))
                self.assertEqual('error', res['state'])
                self.assertIn(error, res['error'])

        # Right shoulder_yaw +150 deg in symmetric coords IS valid (raw -150 within [-172, 142]).
        worker_ok = FakeArmWorker({'R_shoulder_yaw_joint': math.radians(-140.0)})
        card_ok, worker_ok, _, _, done_ok = self._make_card(worker=worker_ok)
        res_ok = card_ok.dispatch('move', _move_args(worker_ok, r_shoulder_yaw=150.0))
        self.assertEqual('running', res_ok['state'])
        self.assertEqual(150.0, res_ok['target_deg']['r_shoulder_yaw'])
        self.assertTrue(done_ok.wait(3.0))
        inst = [p['instruction'] for m, p in worker_ok.calls if m == 'skills.start'][-1]
        self.assertAlmostEqual(math.radians(-150.0), inst['args']['goals'][0][2], places=6)

        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertIsNone(gate.owner)

    def test_symmetric_coords_on_right_both_and_info_current_deg(self):
        # Raw URDF angles: right arm mirrored to match left arm symmetric pose.
        initial = {
            'L_shoulder_pitch_joint': math.radians(15.0),
            'L_shoulder_roll_joint': math.radians(-20.0),
            'L_shoulder_yaw_joint': math.radians(10.0),
            'L_elbow_roll_joint': math.radians(-30.0),
            'L_elbow_yaw_joint': math.radians(5.0),
            'L_wrist_roll_joint': math.radians(-10.0),
            'L_wrist_pitch_joint': math.radians(12.0),
            'R_shoulder_pitch_joint': math.radians(-15.0),  # symmetric +15
            'R_shoulder_roll_joint': math.radians(-25.0),   # symmetric -25
            'R_shoulder_yaw_joint': math.radians(-10.0),    # symmetric +10
            'R_elbow_roll_joint': math.radians(-35.0),      # symmetric -35
            'R_elbow_yaw_joint': math.radians(-5.0),        # symmetric +5
            'R_wrist_roll_joint': math.radians(-8.0),       # symmetric -8
            'R_wrist_pitch_joint': math.radians(-12.0),     # symmetric +12
        }
        worker = FakeArmWorker(initial)
        card, worker, gate, events, done = self._make_card(worker=worker)

        # info.current_deg reports all 14 canvas keys in symmetric coordinates.
        info = card.dispatch('info', {})
        self.assertEqual('ready', info['state'])
        self.assertEqual(14, len(info['current_deg']))
        self.assertEqual(15.0, info['current_deg']['l_shoulder_pitch'])
        self.assertEqual(15.0, info['current_deg']['r_shoulder_pitch'])
        self.assertEqual(-25.0, info['current_deg']['r_shoulder_roll'])
        self.assertEqual(10.0, info['current_deg']['r_shoulder_yaw'])
        self.assertEqual(12.0, info['current_deg']['r_wrist_pitch'])

        # The right arm alone with symmetric +30 pitch, -40 roll, +25 yaw sends raw (-30, -40, -25).
        res_r = card.dispatch('move', _move_args(worker, 'right', shoulder_pitch=30.0, shoulder_roll=-40.0, shoulder_yaw=25.0))
        self.assertEqual('running', res_r['state'])
        self.assertEqual(30.0, res_r['target_deg']['r_shoulder_pitch'])
        self.assertEqual(-40.0, res_r['target_deg']['r_shoulder_roll'])
        self.assertEqual(25.0, res_r['target_deg']['r_shoulder_yaw'])
        self.assertEqual(12.0, res_r['target_deg']['r_wrist_pitch'])
        self.assertTrue(done.wait(3.0))
        r_inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        self.assertEqual(['right_arm'], r_inst['args']['component_names'])
        self.assertEqual(7, len(res_r['target_deg']))
        g7 = r_inst['args']['goals'][0]
        self.assertEqual(7, len(g7))
        self.assertAlmostEqual(math.radians(-30.0), g7[0], places=6)
        self.assertAlmostEqual(math.radians(-40.0), g7[1], places=6)
        self.assertAlmostEqual(math.radians(-25.0), g7[2], places=6)
        self.assertAlmostEqual(initial['R_elbow_roll_joint'], g7[3], places=6)
        self.assertIsNone(gate.owner)

        # The same numbers on both arms produce identical mirrored raw goals on left and right.
        done.clear()
        res_both = card.dispatch('move', _move_args(worker, 'both', shoulder_pitch=30.0, shoulder_roll=-40.0, shoulder_yaw=25.0))
        self.assertEqual('running', res_both['state'])
        self.assertEqual(30.0, res_both['target_deg']['l_shoulder_pitch'])
        self.assertEqual(30.0, res_both['target_deg']['r_shoulder_pitch'])
        self.assertTrue(done.wait(3.0))
        both_inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        g14 = both_inst['args']['goals'][0]
        self.assertAlmostEqual(math.radians(30.0), g14[0], places=6)
        self.assertAlmostEqual(math.radians(-40.0), g14[1], places=6)
        self.assertAlmostEqual(math.radians(25.0), g14[2], places=6)
        self.assertAlmostEqual(math.radians(-30.0), g14[7], places=6)
        self.assertAlmostEqual(math.radians(-40.0), g14[8], places=6)
        self.assertAlmostEqual(math.radians(-25.0), g14[9], places=6)

    def test_positions_accept_the_canvas_text_box_and_reject_anything_but_seven_numbers(self):
        want = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0]
        for value in (want, '0,0,0,0,0,0,5', ' [0, 0, 0, 0, 0, 0, 5.0] '):
            with self.subTest(value=value):
                card, worker, _, _, done = self._make_card()
                res = card.dispatch('move', {'left_positions': value, 'confirm_motion': True})
                self.assertEqual('running', res['state'], res)
                self.assertEqual(want, list(res['target_deg'].values()))
                self.assertTrue(done.wait(3.0))
        for args, error in (
            ({}, 'left_positions or right_positions is required'),
            ({'left_positions': '0,0,0'}, 'left_positions must be 7 numbers, got 3'),
            ({'left_positions': [], 'right_positions': ''}, 'left_positions or right_positions is required'),
            ({'left_positions': '[]'}, 'left_positions must be 7 numbers, got 0'),
            ({'right_positions': '0 0 0 0 0 0 5'}, 'right_positions must be 7 numbers separated by commas'),
            ({'right_positions': '0,,0,0,0,0,0,5'}, 'right_positions must be 7 numbers separated by commas'),
            ({'left_positions': 5}, 'left_positions must be 7 numbers'),
            ({'left_positions': [0, 0, 0, 0, 0, 0, None]}, 'left_positions wrist_pitch must be a finite number'),
            ({'left_positions': '0,0,0,0,0,0,NaN'}, 'left_positions wrist_pitch must be a finite number'),
            # One bad arm rejects the whole request.
            ({'left_positions': want, 'right_positions': [0] * 8}, 'right_positions must be 7 numbers, got 8'),
        ):
            with self.subTest(args=args):
                card, worker, gate, _, _ = self._make_card()
                res = card.dispatch('move', {**args, 'confirm_motion': True})
                self.assertEqual('error', res['state'])
                self.assertEqual(error, res['error'])
                self.assertEqual([], worker.calls)
                self.assertIsNone(gate.owner)

    def test_an_arm_given_empty_keeps_still(self):
        for empty in (None, '', []):
            with self.subTest(empty=empty):
                card, worker, _, _, done = self._make_card()
                res = card.dispatch('move', {
                    'left_positions': empty, 'right_positions': [0, 0, 0, 0, 0, 0, 5], 'confirm_motion': True})
                self.assertEqual('running', res['state'], res)
                self.assertTrue(done.wait(3.0))
                args = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]['args']
                self.assertEqual(['right_arm'], args['component_names'])

    def test_info_frees_the_motion_gate_once_an_unknown_outcome_is_settled(self):
        class LosingWorker(FakeArmWorker):
            lost = True

            def call(self, method, **params):
                if self.lost and method in ('skills.status', 'skills.stop'):
                    raise WorkerError('worker_unreachable')
                return super().call(method, **params)

        card, worker, gate, events, done = self._make_card(worker=LosingWorker())
        res = card.dispatch('move', _move_args(worker, l_wrist_pitch=5.0))
        self.assertTrue(done.wait(3.0))
        self.assertEqual('error', events[-1][1])
        info = card.dispatch('info', {})
        self.assertEqual(res['action_id'], info['active'])
        self.assertEqual('unknown', info['latest']['physical_outcome'])
        self.assertEqual(res['action_id'], gate.owner)

        worker.lost = False
        info = card.dispatch('info', {})
        self.assertIsNone(info['active'])
        self.assertEqual('succeeded', info['latest']['state'])
        self.assertIsNone(gate.owner)
        self.assertIn('unknown action', card.dispatch('action_status', {})['error'])

    def test_move_uses_direct_mode_and_exposes_no_duration(self):
        card, worker, gate, events, done = self._make_card(worker=FakeArmWorker())
        schema = card.get_tool()['inputSchema']
        self.assertNotIn('duration_s', schema['properties'])
        res = card.dispatch('move', _move_args(worker, l_wrist_pitch=20.0))
        self.assertEqual('running', res['state'])
        self.assertNotIn('duration_s', res)
        self.assertTrue(done.wait(3.0))
        inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        self.assertEqual(1, inst['args']['mode'])
        self.assertEqual([1.0], inst['args']['durations'])

    def test_confirmation_required_on_motion_actions_without_side_effects(self):
        missing = object()
        cases = (
            ('move', {'left_positions': [10.0, 0, 0, 0, 0, 0, 0]}),
            ('home', {}),
        )
        for action, payload in cases:
            for value in (missing, False, None, 0, 1, 'true', {}, []):
                worker, gate = Mock(), MotionGate()
                card = ArmControlPlugin({'home_preset': 'avatar_downward'}, worker, gate, urdf=self.urdf_text)
                wrapped = CanvasCard(card)
                wrapped.started = True
                bundle = DriverBundle([wrapped])
                req = {'action': action, **payload}
                if value is not missing:
                    req['confirm_motion'] = value
                with self.subTest(action=action, value=value), patch('threading.Thread') as thread_cls:
                    res = bundle.dispatch('arm_control', req)
                    self.assertEqual('error', res['state'])
                    self.assertIn('confirm_motion', res['error'])
                    worker.call.assert_not_called()
                    thread_cls.assert_not_called()
                    self.assertIsNone(gate.owner)

    def test_stale_or_missing_joint_feedback_rejected_and_subscription_enforces_max_age(self):
        from factory_ros import Subscription

        sub = Subscription('ws://127.0.0.1:0', [], lambda msg: msg)
        self.assertEqual(1, sub.max_age)
        sub.latest = {'states': [{'joint_id': n, 'position': 0.0} for n in ALL_ARM_JOINTS]}
        sub.received = time.monotonic() - sub.max_age - 0.5
        with self.assertRaisesRegex(RuntimeError, 'factory_source_stale'):
            sub.snapshot()

        cases = (
            ('worker_stale', WorkerError('factory_source_stale')),
            ('missing_joint', {'states': [{'joint_id': n, 'position': 0.0} for n in LEFT_ARM_JOINTS[:-1]]}),
            ('missing_states', {'states': None}),
        )
        for label, override in cases:
            with self.subTest(case=label):
                worker = FakeArmWorker()
                worker.joint_reply_override = override
                card, worker, gate, _, _ = self._make_card(worker=worker)
                started = card.dispatch('start', {})
                self.assertEqual('ready', started['state'])
                self.assertIs(False, started['joints_ready'])
                self.assertTrue(started.get('joints_error'))

                info = card.dispatch('info', {})
                self.assertIsNone(info['current_deg'])
                self.assertTrue(info.get('joints_error'))

                for action, payload in (
                    ('move', _move_args(worker, l_shoulder_pitch=10.0)),
                    ('home', {'confirm_motion': True}),
                ):
                    res = card.dispatch(action, payload)
                    self.assertEqual('error', res['state'])
                self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
                self.assertIsNone(gate.owner)

    def test_motion_needs_recent_feedback_and_both_arms_at_rest(self):
        motions = (
            ('move', {'left_positions': [0, 0, 0, 0, 0, 0, 5.0]}),
            ('home', {}),
        )
        no_velocity = {
            'states': [{'joint_id': n, 'position': 0.0} for n in (*ALL_ARM_JOINTS, 'prismatic_joint')],
            'transport': {'receive_age_s': 0.0},
        }
        for age, velocities, override, error in (
            (0.25, {}, None, 'joints_feedback_too_old'),
            (0.0, {'L_shoulder_pitch_joint': 0.06}, None, 'arm_not_at_rest:L_shoulder_pitch_joint'),
            (0.0, {'R_elbow_roll_joint': -0.06}, None, 'arm_not_at_rest:R_elbow_roll_joint'),
            (0.0, {}, no_velocity, 'joints_feedback_velocity_missing'),
            (0.15, {'L_wrist_roll_joint': -0.04, 'prismatic_joint': 0.0}, None, None),
        ):
            for action, payload in motions:
                with self.subTest(action=action, age=age, velocities=velocities, error=error):
                    worker = FakeArmWorker(receive_age_s=age)
                    worker.velocities = velocities
                    worker.joint_reply_override = override
                    card, _, gate, _, done = self._make_card(worker=worker)
                    self.assertIsNotNone(card.dispatch('info', {})['current_deg'])
                    res = card.dispatch(action, {**payload, 'confirm_motion': True})
                    if error is None:
                        self.assertEqual('running', res['state'], res)
                        self.assertTrue(done.wait(3.0))
                        continue
                    self.assertEqual('error', res['state'], res)
                    self.assertIn(error, res['error'])
                    self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
                    self.assertIsNone(gate.owner)

    def test_motion_gate_busy_and_active_action_rejected(self):
        worker, gate = FakeArmWorker(), MotionGate()
        gate.claim('cruzr_arm_gesture_other')
        card, worker, gate, _, _ = self._make_card(worker=worker, gate=gate)
        res = card.dispatch('move', _move_args(worker, l_shoulder_pitch=10.0))
        self.assertEqual('error', res['state'])
        self.assertIn('base_busy:cruzr_arm_gesture_other', res['error'])
        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertEqual('cruzr_arm_gesture_other', gate.owner)

        # Second move while a move is already active is rejected by BuiltinSkillPlugin.
        worker2 = FakeArmWorker(hold_running=True)
        card2, worker2, gate2, events2, done2 = self._make_card(worker=worker2)
        first = card2.dispatch('move', _move_args(worker2, l_shoulder_pitch=10.0))
        self.assertEqual('running', first['state'])
        self.assertTrue(worker2.started_event.wait(2.0))
        second = card2.dispatch('move', _move_args(worker2, l_shoulder_pitch=15.0))
        self.assertEqual('error', second['state'])
        self.assertIn('skill_action_active', second['error'])
        self.assertEqual(1, sum(1 for m, _ in worker2.calls if m == 'skills.start'))
        worker2.release_event.set()
        self.assertTrue(done2.wait(3.0))
        self.assertEqual('completed', events2[-1][1])
        self.assertIsNone(gate2.owner)

    def test_stop_and_cancel_interrupt_active_workflow_without_confirmation(self):
        for stop_action in ('cancel', 'stop'):
            with self.subTest(stop_action=stop_action):
                worker = FakeArmWorker(hold_running=True)
                card, worker, gate, events, done = self._make_card(worker=worker)
                res = card.dispatch('move', _move_args(worker, l_shoulder_pitch=20.0))
                self.assertEqual('running', res['state'])
                self.assertTrue(worker.started_event.wait(2.0))
                deadline = time.monotonic() + 2.0
                while not card.started and time.monotonic() < deadline:
                    time.sleep(0.01)

                stop_res = card.dispatch(stop_action, {})
                self.assertNotEqual('error', stop_res['state'])
                self.assertTrue(done.wait(3.0))
                self.assertEqual('cancelled', events[-1][1])
                self.assertIn('skills.stop', [m for m, _ in worker.calls])
                self.assertIsNone(gate.owner)

        card, worker, _, _, _ = self._make_card()
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertEqual({'state': 'idle'}, card.dispatch('cancel', {}))

    def test_stop_keeps_feedback_until_unstoppable_move_ends(self):
        class StopIgnoringWorker(FakeArmWorker):
            def call(self, method, **params):
                if method == 'skills.stop':
                    return {'action_id': params['action_id'], 'state': 'running', 'accepted': True}
                return super().call(method, **params)

        card, worker, gate, events, done = self._make_card(worker=StopIgnoringWorker(hold_running=True))
        card.dispatch('start', {})
        self.assertEqual('running', card.dispatch('move', _move_args(worker, l_wrist_pitch=5.0))['state'])
        self.assertTrue(worker.started_event.wait(3.0))
        card.dispatch('stop', {})
        self.assertEqual({'arm_control'}, worker.joint_owners)
        self.assertIsNotNone(card.dispatch('info', {})['current_deg'])

        worker.release_event.set()
        self.assertTrue(done.wait(3.0))
        deadline = time.monotonic() + 3.0
        while worker.joint_owners and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(set(), worker.joint_owners)

    def test_joint_subscription_is_restored_after_worker_restart_only_while_started(self):
        class RestartableWorker(FakeArmWorker):
            def call(self, method, **params):
                if method == 'joints.latest' and not self.joint_owners:
                    raise WorkerError('RuntimeError: factory_subscription_not_started')
                return super().call(method, **params)

        card, worker, _, _, done = self._make_card(worker=RestartableWorker())
        move = _move_args(worker, l_wrist_pitch=5.0)
        self.assertTrue(card.dispatch('start', {})['joints_ready'])

        worker.joint_owners.clear()
        self.assertEqual('error', card.dispatch('move', move)['state'])
        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertEqual({'arm_control'}, worker.joint_owners)
        self.assertEqual('running', card.dispatch('move', move)['state'])
        self.assertTrue(done.wait(3.0))

        card.dispatch('stop', {})
        self.assertEqual('error', card.dispatch('move', move)['state'])
        self.assertEqual(set(), worker.joint_owners)

    def test_move_commands_only_the_named_arm(self):
        for field, side in (('l_wrist_pitch', 'left'), ('r_wrist_pitch', 'right')):
            with self.subTest(field=field):
                card, worker, _, _, done = self._make_card()
                res = card.dispatch('move', _move_args(worker, **{field: 5.0}))
                self.assertEqual('running', res['state'], res)
                self.assertEqual(7, len(res['target_deg']))
                self.assertTrue(done.wait(3.0))
                args = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]['args']
                self.assertEqual([f'{side}_arm'], args['component_names'])
                self.assertEqual(7, len(args['goals'][0]))
                self.assertAlmostEqual(math.radians(5.0), abs(args['goals'][0][6]), places=6)

    def _pose(self, lift=0.38, **deg):
        """Joint positions in rad for symmetric l_*/r_*/both-arm degrees; arms hang by default."""
        signs = parse_arm_urdf(self.urdf_text)[1]
        out = {'prismatic_joint': lift}
        for prefix, names in (('l_', LEFT_ARM_JOINTS), ('r_', RIGHT_ARM_JOINTS)):
            for field, name, sign in zip(ARM_JOINT_FIELDS, names, signs):
                value = deg.get(prefix + field, deg.get(field, -90.0 if field == 'shoulder_pitch' else 0.0))
                out[name] = math.radians(value) * (sign if prefix == 'r_' else 1.0)
        return out

    def test_self_collision_is_rejected_before_anything_is_sent(self):
        cases = (
            ('hands meet', {'shoulder_pitch': -60.0}, {'side': 'both', 'elbow_roll': -90.0}, 'right arm'),
            ('one hand reaches the other arm', {'shoulder_pitch': 0.0}, {'side': 'left', 'elbow_roll': -90.0}, 'right arm'),
            # Goal is clear, the way to it is not.
            ('path only', {'shoulder_pitch': -60.0},
             {'side': 'both', 'shoulder_yaw': 90.0, 'elbow_roll': -90.0}, 'right arm'),
            ('hand on the chassis', {'lift': -0.1, 'shoulder_pitch': 0.0},
             {'side': 'right', 'shoulder_pitch': -90.0}, 'chassis'),
            ('hand into the display', {'l_shoulder_pitch': 90.0}, {'side': 'left', 'elbow_roll': -90.0}, 'head'),
        )
        for label, pose, target, part in cases:
            with self.subTest(case=label):
                card, worker, gate, events, _ = self._make_card(worker=FakeArmWorker(self._pose(**pose)))
                res = card.dispatch('move', _move_args(worker, **target))
                self.assertEqual('error', res['state'], res)
                self.assertIn('self_collision', res['error'])
                self.assertIn(part, res['error'])
                self.assertIn(' is clear' if label == 'path only' else 'too close as well', res['error'])
                self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
                self.assertIsNone(gate.owner)
                self.assertEqual([], events)

    def test_common_moves_pass_the_self_collision_check(self):
        cases = (
            ('raise forward', {}, {'side': 'both', 'shoulder_pitch': 0.0}),
            ('raise up', {}, {'side': 'both', 'shoulder_pitch': 90.0}),
            ('out to the side', {}, {'side': 'both', 'shoulder_roll': -90.0}),
            ('lower to hanging', {'shoulder_pitch': 0.0}, {'side': 'both', 'shoulder_pitch': -90.0}),
            ('bend elbow forward after twist', {'shoulder_roll': -7.5, 'shoulder_yaw': -90.0},
             {'side': 'both', 'elbow_roll': -90.0}),
            ('leave the chassis sideways', {'lift': 0.0}, {'side': 'both', 'shoulder_roll': -90.0}),
        )
        for label, pose, target in cases:
            with self.subTest(case=label):
                card, worker, _, _, done = self._make_card(worker=FakeArmWorker(self._pose(**pose)))
                res = card.dispatch('move', _move_args(worker, **target))
                self.assertEqual('running', res['state'], res)
                self.assertTrue(done.wait(3.0))

    def test_collision_frames_match_urdf_forward_kinematics(self):
        model = parse_arm_urdf(self.urdf_text)[2]
        q = [0.45, -0.8, 0.6, -0.75, 0.35, -0.25, 0.4]
        zero_wrist = _arm_fk(self.urdf_text, LEFT_ARM_JOINTS, [0.0] * 7)[1]
        with patch('arm_collision.ARM_SPHERES', ((5, *zero_wrist, 0.01),)):
            (_, left, _), = model._spheres('left', q)
            (_, right, _), = model._spheres('right', q)
        for side_names, got in ((LEFT_ARM_JOINTS, left), (RIGHT_ARM_JOINTS, right)):
            for want, value in zip(_arm_fk(self.urdf_text, side_names, q)[1], got):
                self.assertAlmostEqual(want, value, places=4)

    def test_path_check_never_steps_over_a_close_pass(self):
        # Compare with dense sampling on moves that swing past the body.
        model = parse_arm_urdf(self.urdf_text)[2]
        seen = set()
        for elbow in range(-110, 75, 30):
            for yaw in (-90.0, -45.0, 0.0, 45.0, 90.0):
                start = self._pose(shoulder_pitch=-60.0, shoulder_roll=-10.0)
                goal = self._pose(shoulder_pitch=-30.0, shoulder_roll=-10.0, shoulder_yaw=yaw, elbow_roll=elbow)
                a, b = ({side: [pose[n] for n in names] for side, names in (('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS))}
                        for pose in (start, goal))
                closest = min(
                    min(model.clearances({s: [x + (y - x) * k / 40 for x, y in zip(a[s], b[s])] for s in a}, 0.38).values())
                    for k in range(41))
                try:
                    model.check_path(a, b, 0.38)
                    allowed = True
                except ValueError:
                    allowed = False
                seen.add(allowed)
                if allowed:
                    self.assertGreater(closest, MARGIN_M - 0.005, (elbow, yaw))
                else:
                    self.assertLess(closest, MARGIN_M + 0.02, (elbow, yaw))
        self.assertEqual({True, False}, seen)

    def test_repeated_small_moves_cannot_creep_past_the_margin(self):
        model = parse_arm_urdf(self.urdf_text)[2]

        def arms(elbow):
            pose = self._pose(shoulder_pitch=-60.0, l_elbow_roll=elbow)
            return {'left': [pose[n] for n in LEFT_ARM_JOINTS], 'right': [pose[n] for n in RIGHT_ARM_JOINTS]}

        def closest(elbow):
            return min(model.clearances(arms(elbow), 0.38).values())

        elbow = 0.0
        while elbow > -110.0:
            try:
                model.check_path(arms(elbow), arms(elbow - 0.5), 0.38)
            except ValueError:
                break
            elbow -= 0.5
        self.assertGreaterEqual(closest(elbow), MARGIN_M)
        self.assertLess(closest(elbow - 0.5), MARGIN_M)
        # Already inside the margin: only the way out is open.
        inside = elbow - 1.0
        with self.assertRaisesRegex(ValueError, 'already within 2 cm of right arm and would get closer'):
            model.check_path(arms(inside), arms(inside - 0.5), 0.38)
        model.check_path(arms(inside), arms(elbow + 10.0), 0.38)

    def test_home_unconfigured_rejected_and_preset_matches_gesture_timeout(self):
        card_none, worker_none, gate_none, _, _ = self._make_card(cfg={})
        self.assertIs(False, card_none.dispatch('start', {})['home_configured'])
        worker_none.calls.clear()
        res_none = card_none.dispatch('home', {'confirm_motion': True})
        self.assertEqual('error', res_none['state'])
        self.assertIn('arm_control_home_not_configured', res_none['error'])
        self.assertEqual([], worker_none.calls)
        self.assertIsNone(gate_none.owner)

        card_blocked, _, _, _, _ = self._make_card(cfg={'home_preset': 'servo_disable'})
        res_blocked = card_blocked.dispatch('home', {'confirm_motion': True})
        self.assertEqual('error', res_blocked['state'])
        self.assertIn('home_preset_blocked', res_blocked['error'])

        card_preset, worker_preset, gate_preset, events_p, done_p = self._make_card(cfg={'home_preset': 'avatar_downward'})
        res_preset = card_preset.dispatch('home', {'confirm_motion': True})
        self.assertEqual('running', res_preset['state'])
        self.assertEqual('avatar_downward', res_preset['preset_id'])
        self.assertIsNone(res_preset['target_deg'])
        self.assertTrue(done_p.wait(3.0))
        self.assertEqual('completed', events_p[-1][1])
        inst = [p['instruction'] for m, p in worker_preset.calls if m == 'skills.start'][-1]
        self.assertEqual('avatar/avatar_downward', inst['actionId'])
        self.assertIsNone(gate_preset.owner)

        # Same preset uses the same completionTimeoutMs as arm_gesture and fits within x-completion.timeout.
        gesture_inst = FactoryMotionPlugin({}, Mock(), MotionGate())._instruction({'preset_id': 'avatar_downward'})
        self.assertEqual(gesture_inst['completionTimeoutMs'], inst['completionTimeoutMs'])
        completion_timeout_s = card_preset.get_tool()['inputSchema']['x-completion']['timeout']
        self.assertGreater(completion_timeout_s, inst['completionTimeoutMs'] / 1000.0)

    def test_internal_execute_action_rejected(self):
        card, worker, _, _, _ = self._make_card()
        res = card.dispatch('execute', {'confirm_motion': True, '_instruction': {'actionId': 'avatar/avatar_home'}})
        self.assertEqual('error', res['state'])
        self.assertEqual([], worker.calls)

    def test_joints_subscription_owner_refcounting_and_arm_control_lifecycle(self):
        from factory_ros import FactorySensors
        from native_backend import NativeBackend

        closed = []
        with patch('factory_ros.Subscription.start', lambda s: s), patch(
            'factory_ros.Subscription.close', lambda s: closed.append(s)
        ):
            factory = FactorySensors()
            backend = NativeBackend(Mock(), rpc=Mock(), factory=factory)

            class BackendWorker:
                def call(self, method, **params):
                    return backend.call(method, params)

            worker = BackendWorker()
            card, _, _, _, _ = self._make_card(worker=worker)

            res_loading = card.dispatch('start', {})
            self.assertEqual('ready', res_loading['state'])
            self.assertIs(False, res_loading['joints_ready'])
            self.assertIn('factory_source_loading', res_loading['joints_error'])
            self.assertEqual({'arm_control'}, factory.joint_owners)
            res_early_move = card.dispatch('move', {'left_positions': [10.0, 0, 0, 0, 0, 0, 0], 'confirm_motion': True})
            self.assertEqual('error', res_early_move['state'])
            self.assertIn('factory_source_loading', res_early_move['error'])

            reader = factory.readers[('joints', '')]
            reader.latest = {
                'states': [{'joint_id': n, 'position': 0.0} for n in (*ALL_ARM_JOINTS, 'prismatic_joint')],
                'timing': {'receipt_stamp_ns': time.time_ns()},
            }
            reader.received = time.monotonic()
            backend.call('joints.start', {})
            self.assertEqual({'default', 'arm_control'}, factory.joint_owners)
            started_ok = card.dispatch('start', {})
            self.assertEqual('ready', started_ok['state'])
            self.assertIs(True, started_ok['joints_ready'])
            self.assertNotIn('joints_error', started_ok)

            stop_joints = backend.call('joints.stop', {})
            self.assertTrue(stop_joints.get('deferred'))
            self.assertEqual({'arm_control'}, factory.joint_owners)
            self.assertEqual([], closed)
            self.assertEqual('ready', card.dispatch('info', {})['state'])

            self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
            self.assertEqual(set(), factory.joint_owners)
            self.assertEqual(1, len(closed))
            with self.assertRaisesRegex(RuntimeError, 'factory_subscription_not_started'):
                backend.call('joints.latest', {})

    def test_described_zero_pose_and_direction_match_urdf(self):
        # Hand direction from the shoulder, as (forward, left, up), for the left arm.
        def direction(pitch, roll, elbow=0.0, yaw=0.0):
            q = [math.radians(v) for v in (pitch, roll, yaw, elbow, 0.0, 0.0, 0.0)]
            points, _ = _arm_fk(self.urdf_text, LEFT_ARM_JOINTS, q)
            start, end = (points[4], points[5]) if elbow else (points[1], points[3])
            delta = [e - s for s, e in zip(start, end)]
            norm = math.sqrt(sum(v * v for v in delta))
            return [v / norm for v in delta]

        for expected, pose in (
            ((0, 0, -1), (-90.0, 0.0)),
            ((1, 0, 0), (0.0, 0.0)),
            ((0, 0, 1), (90.0, 0.0)),
            ((0, 1, 0), (-90.0, -90.0)),
            ((0, -1, 0), (-90.0, 0.0, -90.0)),
            ((1, 0, 0), (-90.0, 0.0, -90.0, -90.0)),
            ((-1, 0, 0), (-90.0, 0.0, -90.0, 90.0)),
        ):
            with self.subTest(pose=pose):
                for want, got in zip(expected, direction(*pose)):
                    self.assertAlmostEqual(want, got, places=2)

        props = self._make_card()[0].get_tool()['inputSchema']['properties']
        for arm in ('left', 'right'):
            text = props[f'{arm}_positions']['description']
            self.assertIn('-90 = arm hanging down, 0 = arm level forward', text)
            self.assertIn('0 = at the side, -90 = level out to the side', text)
            self.assertIn('inward at 0, forward at -90, backward at 90', text)
            self.assertIn('0 = straight, negative bends the forearm to the side set by shoulder_yaw', text)

    def test_large_move_is_one_workflow_and_completion_reports_measured_angles(self):
        class MovingWorker(FakeArmWorker):
            def call(self, method, **params):
                if method == 'skills.start':
                    self.positions.update(zip(LEFT_ARM_JOINTS, params['instruction']['args']['goals'][0]))
                return super().call(method, **params)

        card, worker, gate, events, done = self._make_card(
            worker=MovingWorker({'L_shoulder_pitch_joint': math.radians(-90.0), 'prismatic_joint': 0.38}))
        res = card.dispatch('move', _move_args(worker, l_shoulder_pitch=0.0))
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        self.assertEqual(1, sum(m == 'skills.start' for m, _ in worker.calls))
        self.assertEqual('completed', events[-1][1])
        self.assertEqual('succeeded', events[-1][2]['state'])
        self.assertEqual(0.0, events[-1][2]['current_deg']['l_shoulder_pitch'])
        self.assertIsNone(gate.owner)

    def test_completion_is_sent_when_joint_feedback_is_lost(self):
        card, worker, _, events, done = self._make_card(worker=FakeArmWorker(hold_running=True))
        self.assertEqual('running', card.dispatch(
            'move', _move_args(worker, l_wrist_pitch=5.0))['state'])
        worker.joint_reply_override = {}
        worker.release_event.set()
        self.assertTrue(done.wait(3.0))
        self.assertEqual('completed', events[-1][1])
        self.assertEqual('joints_feedback_states_missing', events[-1][2]['joints_error'])
        self.assertNotIn('current_deg', events[-1][2])


if __name__ == '__main__':
    unittest.main()
