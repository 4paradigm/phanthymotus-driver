"""Offline unit tests for UBTECH Cruzr Y1 arm_control card."""
from __future__ import annotations

import copy
import math
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import yaml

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
        base = {name: 0.0 for name in ALL_ARM_JOINTS}
        if positions_rad:
            base.update(positions_rad)
        self.positions = base
        self.receive_age_s = receive_age_s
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
                'states': [{'joint_id': k, 'position': v} for k, v in self.positions.items()],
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

    def test_schema_contract_and_config_disabled_by_default(self):
        config = yaml.safe_load((self.root / 'config.yaml').read_text(encoding='utf-8'))
        manifest = yaml.safe_load((self.root / 'driver.yaml').read_text(encoding='utf-8'))
        self.assertIn('arm_control', config['plugins'])
        self.assertIs(False, config['plugins']['arm_control']['enabled'])
        self.assertEqual(30.0, config['plugins']['arm_control']['max_step_deg'])
        self.assertIs(ArmControlPlugin.PRESETS, FactoryMotionPlugin.PRESETS)
        self.assertNotIn('arm_control', [c['name'] for c in manifest['cards']])
        self.assertNotIn('arm_control', [p.get_tool()['name'] for p in build_plugins(config, 'test', None)])

        enabled_cfg = copy.deepcopy(config)
        enabled_cfg['plugins']['arm_control']['enabled'] = True
        enabled_names = [p.get_tool()['name'] for p in build_plugins(enabled_cfg, 'test', None)]
        self.assertIn('arm_control', enabled_names)

        card, _, _, _, _ = self._make_card()
        defn = card.get_tool()
        self.assertEqual('arm_control', defn['name'])
        self.assertEqual('actuator', defn['type'])
        schema = defn['inputSchema']
        self.assertEqual(['arm_l', 'arm_r'], schema['x-resource'])
        self.assertIs(True, schema['x-is-dangerous'])
        self.assertEqual(['move', 'move_separate', 'home'], schema['x-completion']['actions'])
        self.assertEqual(['left', 'right', 'both'], schema['properties']['side']['enum'])

        self.assertEqual('左·肩前后摆 (°)', schema['properties']['l_shoulder_pitch']['title'])
        self.assertEqual('右·肩前后摆 (°)', schema['properties']['r_shoulder_pitch']['title'])
        self.assertTrue(schema['properties']['l_shoulder_pitch']['description'].startswith('范围 ['))
        self.assertAlmostEqual(-165.0, schema['properties']['l_shoulder_pitch']['minimum'], places=1)
        self.assertAlmostEqual(165.0, schema['properties']['l_shoulder_pitch']['maximum'], places=1)
        self.assertIn('左/双臂', schema['properties']['shoulder_yaw']['description'])
        self.assertIn('右', schema['properties']['shoulder_yaw']['description'])

        confirm_prop = schema['properties']['confirm_motion']
        self.assertEqual('boolean', confirm_prop['type'])
        self.assertNotIn('default', confirm_prop)
        for act in ('move', 'move_separate', 'home'):
            self.assertIn('confirm_motion', schema['x-action-params'][act]['params'])
            self.assertIn('confirm_motion', schema['x-action-params'][act]['required'])
        for act in ('start', 'info', 'stop', 'cancel', 'action_status'):
            self.assertNotIn('confirm_motion', schema['x-action-params'][act]['params'])

    def test_urdf_mirror_signs_match_3d_sagittal_fk(self):
        limits, signs, err = parse_arm_urdf(self.urdf_text)
        self.assertEqual('', err)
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

    def test_asymmetric_urdf_disables_both_mirror_only(self):
        root = ET.fromstring(self.urdf_text)
        for joint in root.findall('joint'):
            if joint.attrib.get('name') == 'R_shoulder_pitch_joint':
                joint.find('axis').attrib['xyz'] = '1 1 0'
        broken_sym = ET.tostring(root, encoding='unicode')
        card, worker, gate, _, _ = self._make_card(urdf=broken_sym)
        self.assertIsNone(card.mirror_signs)
        self.assertEqual(['left', 'right'], card.get_tool()['inputSchema']['properties']['side']['enum'])

        res = card.dispatch('move', {'side': 'both', 'shoulder_pitch': 10.0, 'confirm_motion': True})
        self.assertEqual('error', res['state'])
        self.assertIn('arm_mirror_unavailable', res['error'])
        self.assertEqual([], worker.calls)
        self.assertIsNone(gate.owner)

    def test_missing_or_invalid_urdf_fails_closed(self):
        for bad_urdf in (None, '', '<robot/>', '<not-xml', '<robot><joint name="L_shoulder_pitch_joint" type="fixed"/></robot>'):
            with self.subTest(bad_urdf=bad_urdf):
                worker, gate = FakeArmWorker(), MotionGate()
                card = ArmControlPlugin({'home_preset': 'avatar_downward'}, worker, gate, urdf=bad_urdf)
                self.assertTrue(card.urdf_error)
                self.assertEqual({}, card.limits_rad)
                self.assertNotIn('minimum', card.get_tool()['inputSchema']['properties']['l_shoulder_pitch'])

                self.assertEqual('error', card.dispatch('start', {})['state'])
                for action, payload in (
                    ('move', {'side': 'left', 'shoulder_pitch': 0.0, 'confirm_motion': True}),
                    ('move_separate', {'l_shoulder_pitch': 0.0, 'confirm_motion': True}),
                    ('home', {'confirm_motion': True}),
                ):
                    res = card.dispatch(action, payload)
                    self.assertEqual('error', res['state'])
                    self.assertIn('arm_urdf_limits_unavailable', res['error'])
                self.assertEqual([], worker.calls)
                self.assertIsNone(gate.owner)

    def test_limit_rejection_rejects_out_of_urdf_bounds(self):
        card, worker, gate, _, _ = self._make_card()
        # L_shoulder_roll_joint upper limit is 0.0698 rad (~4.0 deg); 10 deg must be rejected.
        res = card.dispatch('move', {'side': 'left', 'shoulder_roll': 10.0, 'confirm_motion': True})
        self.assertEqual('error', res['state'])
        self.assertIn('L_shoulder_roll_joint', res['error'])
        self.assertIn('outside URDF limit', res['error'])

        # L_shoulder_yaw_joint lower is -142 deg; -150 deg fails on left.
        res2 = card.dispatch('move', {'side': 'left', 'shoulder_yaw': -150.0, 'confirm_motion': True})
        self.assertEqual('error', res2['state'])
        self.assertIn('L_shoulder_yaw_joint', res2['error'])

        # R_shoulder_yaw_joint upper is +142 deg; +150 deg fails on right.
        res3 = card.dispatch('move_separate', {'r_shoulder_yaw': 150.0, 'confirm_motion': True})
        self.assertEqual('error', res3['state'])
        self.assertIn('R_shoulder_yaw_joint', res3['error'])

        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertIsNone(gate.owner)

    def test_unfilled_joints_preserve_current_angles_and_both_mirrors(self):
        initial = {
            'L_shoulder_pitch_joint': math.radians(15.0),
            'L_shoulder_roll_joint': math.radians(-20.0),
            'L_shoulder_yaw_joint': math.radians(10.0),
            'L_elbow_roll_joint': math.radians(-30.0),
            'L_elbow_yaw_joint': math.radians(5.0),
            'L_wrist_roll_joint': math.radians(-10.0),
            'L_wrist_pitch_joint': math.radians(12.0),
            'R_shoulder_pitch_joint': math.radians(-15.0),
            'R_shoulder_roll_joint': math.radians(-25.0),
            'R_shoulder_yaw_joint': math.radians(-10.0),
            'R_elbow_roll_joint': math.radians(-35.0),
            'R_elbow_yaw_joint': math.radians(-5.0),
            'R_wrist_roll_joint': math.radians(-8.0),
            'R_wrist_pitch_joint': math.radians(-12.0),
        }
        worker = FakeArmWorker(initial)
        card, worker, gate, events, done = self._make_card(worker=worker)

        # Single-arm partial update: only shoulder_pitch and elbow_roll specified.
        res = card.dispatch('move', {
            'side': 'left',
            'shoulder_pitch': 45.0,
            'elbow_roll': -60.0,
            'confirm_motion': True,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        self.assertEqual('completed', events[-1][1])
        starts = [p['instruction'] for m, p in worker.calls if m == 'skills.start']
        self.assertEqual('move_components_json', starts[0]['actionId'])
        self.assertEqual(['left_arm'], starts[0]['args']['component_names'])
        self.assertEqual(1, starts[0]['args']['mode'])
        goal = starts[0]['args']['goals'][0]
        self.assertEqual(7, len(goal))
        self.assertAlmostEqual(math.radians(45.0), goal[0], places=6)
        self.assertAlmostEqual(initial['L_shoulder_roll_joint'], goal[1], places=6)
        self.assertAlmostEqual(initial['L_shoulder_yaw_joint'], goal[2], places=6)
        self.assertAlmostEqual(math.radians(-60.0), goal[3], places=6)
        self.assertAlmostEqual(initial['L_elbow_yaw_joint'], goal[4], places=6)
        self.assertAlmostEqual(initial['L_wrist_roll_joint'], goal[5], places=6)
        self.assertAlmostEqual(initial['L_wrist_pitch_joint'], goal[6], places=6)
        self.assertIsNone(gate.owner)

        # Dual-arm symmetric mirror: pitch(-1), roll(+1), yaw(-1).
        done.clear()
        res_both = card.dispatch('move', {
            'side': 'both',
            'shoulder_pitch': 30.0,
            'shoulder_roll': -40.0,
            'shoulder_yaw': 25.0,
            'confirm_motion': True,
        })
        self.assertEqual('running', res_both['state'])
        self.assertTrue(done.wait(3.0))
        both_inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        self.assertEqual(['left_arm', 'right_arm'], both_inst['args']['component_names'])
        g14 = both_inst['args']['goals'][0]
        self.assertEqual(14, len(g14))
        self.assertAlmostEqual(math.radians(30.0), g14[0], places=6)
        self.assertAlmostEqual(math.radians(-40.0), g14[1], places=6)
        self.assertAlmostEqual(math.radians(25.0), g14[2], places=6)
        self.assertAlmostEqual(math.radians(-30.0), g14[7], places=6)
        self.assertAlmostEqual(math.radians(-40.0), g14[8], places=6)
        self.assertAlmostEqual(math.radians(-25.0), g14[9], places=6)
        # Unspecified elbow/wrist joints remain at current angles.
        self.assertAlmostEqual(initial['L_elbow_roll_joint'], g14[3], places=6)
        self.assertAlmostEqual(initial['R_elbow_roll_joint'], g14[10], places=6)

    def test_speed_limit_stretches_duration_and_rejects_above_max_duration(self):
        worker = FakeArmWorker()
        card, worker, gate, events, done = self._make_card(
            cfg={'speed_deg_s': 20.0, 'max_speed_deg_s': 30.0, 'min_duration_s': 1.0, 'max_duration_s': 5.0, 'max_step_deg': 180.0},
            worker=worker,
        )
        # 90 deg in 1.5 s => 60 deg/s > 30 deg/s cap => stretched to 3.0 s.
        res = card.dispatch('move', {
            'side': 'left',
            'shoulder_pitch': 90.0,
            'duration_s': 1.5,
            'confirm_motion': True,
        })
        self.assertEqual('running', res['state'])
        self.assertAlmostEqual(3.0, res['duration_s'], places=4)
        self.assertAlmostEqual(1.5, res['requested_duration_s'], places=4)
        self.assertIn('note', res)
        self.assertTrue(done.wait(3.0))
        inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        self.assertAlmostEqual(3.0, inst['args']['durations'][0], places=4)

        # 160 deg at <= 30 deg/s needs 5.33 s > max_duration_s=5.0 => rejected.
        worker.calls.clear()
        res_too_far = card.dispatch('move', {
            'side': 'left',
            'shoulder_pitch': 160.0,
            'confirm_motion': True,
        })
        self.assertEqual('error', res_too_far['state'])
        self.assertIn('max_duration_s', res_too_far['error'])
        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertIsNone(gate.owner)

    def test_confirmation_required_on_motion_actions_without_side_effects(self):
        missing = object()
        cases = (
            ('move', {'side': 'left', 'shoulder_pitch': 10.0}),
            ('move_separate', {'l_shoulder_pitch': 10.0}),
            ('home', {'side': 'both'}),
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

    def test_stale_or_missing_joint_feedback_rejected(self):
        cases = (
            ('stale_receive_age', {'states': [{'joint_id': n, 'position': 0.0} for n in ALL_ARM_JOINTS],
                                   'transport': {'receive_age_s': 2.5}}),
            ('stale_receipt_stamp', {'states': [{'joint_id': n, 'position': 0.0} for n in ALL_ARM_JOINTS],
                                     'timing': {'receipt_stamp_ns': time.time_ns() - 5_000_000_000}}),
            ('missing_freshness', {'states': [{'joint_id': n, 'position': 0.0} for n in ALL_ARM_JOINTS]}),
            ('source_stale', {'source_state': 'stale', 'states': [], 'transport': {'receive_age_s': 0.05}}),
            ('missing_joint', {'states': [{'joint_id': n, 'position': 0.0} for n in LEFT_ARM_JOINTS[:-1]],
                               'transport': {'receive_age_s': 0.05}}),
            ('worker_error', WorkerError('factory_source_stale')),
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
                res = card.dispatch('move', {'side': 'left', 'shoulder_pitch': 10.0, 'confirm_motion': True})
                self.assertEqual('error', res['state'])
                self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
                self.assertIsNone(gate.owner)

    def test_motion_gate_busy_rejected(self):
        worker, gate = FakeArmWorker(), MotionGate()
        gate.claim('cruzr_arm_gesture_other')
        card, worker, gate, _, _ = self._make_card(worker=worker, gate=gate)
        res = card.dispatch('move', {'side': 'left', 'shoulder_pitch': 10.0, 'confirm_motion': True})
        self.assertEqual('error', res['state'])
        self.assertIn('base_busy:cruzr_arm_gesture_other', res['error'])
        self.assertEqual([], worker.calls)
        self.assertEqual('cruzr_arm_gesture_other', gate.owner)

    def test_stop_and_cancel_interrupt_active_workflow_without_confirmation(self):
        for stop_action in ('cancel', 'stop'):
            with self.subTest(stop_action=stop_action):
                worker = FakeArmWorker(hold_running=True)
                card, worker, gate, events, done = self._make_card(worker=worker)
                res = card.dispatch('move', {'side': 'left', 'shoulder_pitch': 20.0, 'confirm_motion': True})
                self.assertEqual('running', res['state'])
                self.assertTrue(worker.started_event.wait(2.0))
                # Wait briefly until BuiltinSkillPlugin marks started=True.
                deadline = time.monotonic() + 2.0
                while not card.started and time.monotonic() < deadline:
                    time.sleep(0.01)

                stop_res = card.dispatch(stop_action, {})
                self.assertNotEqual('error', stop_res['state'])
                self.assertTrue(done.wait(3.0))
                self.assertEqual('cancelled', events[-1][1])
                self.assertIn('skills.stop', [m for m, _ in worker.calls])
                self.assertIsNone(gate.owner)

        # Idle stop/cancel returns idle cleanly.
        card, worker, _, _, _ = self._make_card()
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertEqual({'state': 'idle'}, card.dispatch('cancel', {}))

    def test_home_unconfigured_rejected_and_configured_preset_or_pose_works(self):
        # Unconfigured home -> fail closed.
        card_none, worker_none, gate_none, _, _ = self._make_card(cfg={})
        res_none = card_none.dispatch('home', {'confirm_motion': True})
        self.assertEqual('error', res_none['state'])
        self.assertIn('arm_control_home_not_configured', res_none['error'])
        self.assertEqual([], worker_none.calls)
        self.assertIsNone(gate_none.owner)

        # Blocked preset -> fail closed.
        card_blocked, _, _, _, _ = self._make_card(cfg={'home_preset': 'servo_disable'})
        res_blocked = card_blocked.dispatch('home', {'confirm_motion': True})
        self.assertEqual('error', res_blocked['state'])
        self.assertIn('home_preset_blocked', res_blocked['error'])

        # Valid factory preset avatar_downward -> rejects single side, executes both.
        card_preset, worker_preset, gate_preset, events_p, done_p = self._make_card(cfg={'home_preset': 'avatar_downward'})
        res_single = card_preset.dispatch('home', {'side': 'left', 'confirm_motion': True})
        self.assertEqual('error', res_single['state'])
        self.assertIn('home_preset_requires_side_both', res_single['error'])

        res_preset = card_preset.dispatch('home', {'confirm_motion': True})
        self.assertEqual('running', res_preset['state'])
        self.assertEqual('avatar_downward', res_preset['preset_id'])
        self.assertTrue(done_p.wait(3.0))
        self.assertEqual('completed', events_p[-1][1])
        inst = [p['instruction'] for m, p in worker_preset.calls if m == 'skills.start'][-1]
        self.assertEqual('avatar/avatar_downward', inst['actionId'])
        self.assertIsNone(gate_preset.owner)

        # Configured home_pose_deg -> dispatches move_components_json mode=1.
        pose = {name: 0.0 for name in ALL_ARM_JOINTS}
        pose['L_elbow_roll_joint'] = -25.0
        card_pose, worker_pose, gate_pose, events_pose, done_pose = self._make_card(cfg={'home_pose_deg': pose})
        res_pose = card_pose.dispatch('home', {'side': 'left', 'confirm_motion': True})
        self.assertEqual('running', res_pose['state'])
        self.assertTrue(done_pose.wait(3.0))
        self.assertEqual('completed', events_pose[-1][1])
        pose_inst = [p['instruction'] for m, p in worker_pose.calls if m == 'skills.start'][-1]
        self.assertEqual('move_components_json', pose_inst['actionId'])
        self.assertEqual(['left_arm'], pose_inst['args']['component_names'])
        self.assertAlmostEqual(math.radians(-25.0), pose_inst['args']['goals'][0][3], places=6)
        self.assertIsNone(gate_pose.owner)

    def test_internal_execute_action_rejected(self):
        card, worker, _, _, _ = self._make_card()
        res = card.dispatch('execute', {'confirm_motion': True, '_instruction': {'actionId': 'avatar/avatar_home'}})
        self.assertEqual('error', res['state'])
        self.assertEqual([], worker.calls)


    def test_move_separate_and_default_duration_and_hold_tolerance(self):
        # Held joint 0.3 deg outside URDF upper limit (within 0.5 deg tolerance) clamps to limit.
        l_roll_hi = math.degrees(parse_arm_urdf(self.urdf_text)[0]['L_shoulder_roll_joint'][1])
        initial = {
            'L_shoulder_roll_joint': math.radians(l_roll_hi + 0.3),
            'R_elbow_roll_joint': math.radians(-10.0),
        }
        worker = FakeArmWorker(initial)
        card, worker, gate, events, done = self._make_card(worker=worker)

        self.assertEqual('ready', card.dispatch('start', {})['state'])
        info = card.dispatch('info', {})
        self.assertEqual('ready', info['state'])
        self.assertTrue(info['limits_loaded'])
        self.assertTrue(info['joints_fresh'])

        # Move L_shoulder_pitch by 30 deg with duration_s omitted => 30 / 20 = 1.5 s.
        res = card.dispatch('move_separate', {
            'l_shoulder_pitch': 30.0,
            'r_elbow_roll': -35.0,
            'confirm_motion': True,
        })
        self.assertEqual('running', res['state'])
        self.assertAlmostEqual(1.5, res['duration_s'], places=4)
        self.assertTrue(done.wait(3.0))
        inst = [p['instruction'] for m, p in worker.calls if m == 'skills.start'][-1]
        g14 = inst['args']['goals'][0]
        self.assertAlmostEqual(math.radians(30.0), g14[0], places=6)
        # Held L_shoulder_roll_joint was clamped back to URDF upper limit.
        self.assertAlmostEqual(math.radians(l_roll_hi), g14[1], places=6)
        self.assertAlmostEqual(math.radians(-35.0), g14[10], places=6)
        self.assertIsNone(gate.owner)

        # Held joint far beyond tolerance (2.0 deg > 0.5 deg) must fail closed.
        worker_bad = FakeArmWorker({'L_shoulder_roll_joint': math.radians(l_roll_hi + 2.0)})
        card_bad, worker_bad, gate_bad, _, _ = self._make_card(worker=worker_bad)
        res_bad = card_bad.dispatch('move', {'side': 'left', 'shoulder_pitch': 10.0, 'confirm_motion': True})
        self.assertEqual('error', res_bad['state'])
        self.assertIn('outside URDF limit', res_bad['error'])
        self.assertFalse(any(m == 'skills.start' for m, _ in worker_bad.calls))
        self.assertIsNone(gate_bad.owner)

        # Explicit commanded joint even 0.1 deg beyond URDF limit has zero tolerance and must fail.
        res_explicit = card.dispatch('move', {'side': 'left', 'shoulder_roll': l_roll_hi + 0.1, 'confirm_motion': True})
        self.assertEqual('error', res_explicit['state'])
        self.assertIn('outside URDF limit', res_explicit['error'])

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

            # Start arm_control alone before first frame arrives -> ready with joints_ready=False, move rejected.
            res_loading = card.dispatch('start', {})
            self.assertEqual('ready', res_loading['state'])
            self.assertIs(False, res_loading['joints_ready'])
            self.assertIn('factory_source_loading', res_loading['joints_error'])
            self.assertEqual({'arm_control'}, factory.joint_owners)
            res_early_move = card.dispatch('move', {'side': 'left', 'shoulder_pitch': 10.0, 'confirm_motion': True})
            self.assertEqual('error', res_early_move['state'])
            self.assertIn('factory_source_loading', res_early_move['error'])

            # Populate fresh joint frame; also simulate joints sensor card starting (default owner).
            reader = factory.readers[('joints', '')]
            reader.latest = {
                'states': [{'joint_id': n, 'position': 0.0} for n in ALL_ARM_JOINTS],
                'timing': {'receipt_stamp_ns': time.time_ns()},
            }
            reader.received = time.monotonic()
            backend.call('joints.start', {})
            self.assertEqual({'default', 'arm_control'}, factory.joint_owners)
            started_ok = card.dispatch('start', {})
            self.assertEqual('ready', started_ok['state'])
            self.assertIs(True, started_ok['joints_ready'])
            self.assertNotIn('joints_error', started_ok)

            # Stopping joints sensor card must NOT close the subscription while arm_control still owns it.
            stop_joints = backend.call('joints.stop', {})
            self.assertTrue(stop_joints.get('deferred'))
            self.assertEqual({'arm_control'}, factory.joint_owners)
            self.assertEqual([], closed)
            self.assertEqual('ready', card.dispatch('info', {})['state'])

            # Stopping arm_control releases the last owner and closes the subscription.
            self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
            self.assertEqual(set(), factory.joint_owners)
            self.assertEqual(1, len(closed))
            with self.assertRaisesRegex(RuntimeError, 'factory_subscription_not_started'):
                backend.call('joints.latest', {})

    def test_max_step_deg_enforced_and_home_preset_exempt(self):
        # Default max_step_deg=30.0 rejects any commanded joint moving > 30 deg.
        card, worker, gate, _, _ = self._make_card(cfg={'home_preset': 'avatar_downward'})
        res = card.dispatch('move', {'side': 'left', 'shoulder_pitch': 35.0, 'confirm_motion': True})
        self.assertEqual('error', res['state'])
        self.assertIn('L_shoulder_pitch_joint', res['error'])
        self.assertIn('35.00', res['error'])
        self.assertIn('30', res['error'])
        self.assertFalse(any(m == 'skills.start' for m, _ in worker.calls))
        self.assertIsNone(gate.owner)

        # Dual-arm mirror: right arm is at +5 deg, mirrored target -30 deg => 35 deg step rejected.
        worker_r = FakeArmWorker({'R_shoulder_pitch_joint': math.radians(5.0)})
        card_r, worker_r, gate_r, _, _ = self._make_card(cfg={}, worker=worker_r)
        res_r = card_r.dispatch('move', {'side': 'both', 'shoulder_pitch': 30.0, 'confirm_motion': True})
        self.assertEqual('error', res_r['state'])
        self.assertIn('R_shoulder_pitch_joint', res_r['error'])
        self.assertIn('35.00', res_r['error'])
        self.assertIsNone(gate_r.owner)

        # move_separate also enforces max_step_deg.
        res_sep = card.dispatch('move_separate', {'r_elbow_roll': -31.0, 'confirm_motion': True})
        self.assertEqual('error', res_sep['state'])
        self.assertIn('R_elbow_roll_joint', res_sep['error'])
        self.assertIn('31.00', res_sep['error'])

        # home_pose_deg exceeding max_step_deg is rejected.
        pose = {name: 0.0 for name in ALL_ARM_JOINTS}
        pose['L_elbow_roll_joint'] = -45.0
        card_hp, _, gate_hp, _, _ = self._make_card(cfg={'home_pose_deg': pose})
        res_hp = card_hp.dispatch('home', {'side': 'left', 'confirm_motion': True})
        self.assertEqual('error', res_hp['state'])
        self.assertIn('L_elbow_roll_joint', res_hp['error'])
        self.assertIn('45.00', res_hp['error'])
        self.assertIsNone(gate_hp.owner)

        # home_preset is exempt from max_step_deg even when joints are far (90 deg) from zero.
        worker_far = FakeArmWorker({'L_shoulder_pitch_joint': math.radians(90.0)})
        card_pre, worker_pre, gate_pre, events_pre, done_pre = self._make_card(
            cfg={'home_preset': 'avatar_downward', 'max_step_deg': 30.0},
            worker=worker_far,
        )
        res_pre = card_pre.dispatch('home', {'confirm_motion': True})
        self.assertEqual('running', res_pre['state'])
        self.assertTrue(done_pre.wait(3.0))
        self.assertEqual('completed', events_pre[-1][1])
        self.assertIsNone(gate_pre.owner)

        # Customer can widen max_step_deg in config.
        card_wide, worker_wide, gate_wide, events_w, done_w = self._make_card(cfg={'max_step_deg': 60.0})
        res_w = card_wide.dispatch('move', {'side': 'left', 'shoulder_pitch': 50.0, 'confirm_motion': True})
        self.assertEqual('running', res_w['state'])
        self.assertTrue(done_w.wait(3.0))
        self.assertEqual('completed', events_w[-1][1])
        self.assertIsNone(gate_wide.owner)

if __name__ == '__main__':
    unittest.main()