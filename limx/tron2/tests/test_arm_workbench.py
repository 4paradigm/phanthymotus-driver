"""Offline kinematics, routing, two-stage ACP completion, safety-lock, and fallback tests for TRON2 arm_control workbench actions."""
import asyncio
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import AsyncMock, patch

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))

import aiohttp
from aiohttp import web

from completion import ARM_ACP_TIMEOUT, ACP_TIMEOUT
from device import Adapter
from pose import Geometry, NOMINAL_HOME
from reset import ARM_NAMES, DEFAULT_NATURAL_HOME_Q
from skeleton import JOINT_NAMES
from state import joint_state
from test_sensors import info, joints, settings
from vendor import MoveError, RobotReader, validate_movej
from workbench import (
    RAISE_TO_WORKBENCH_DEFAULT_TIME,
    WORKBENCH_HIGH_RETRACT_Q,
    WORKBENCH_INTERMEDIATE_Q,
    WORKBENCH_READY_Q,
    arm_ee_positions,
    needs_intermediate_for_raise,
    needs_intermediate_for_reset,
    plan_raise_to_workbench,
    plan_reset_stages,
    validate_raise_time,
)

EXPECTED_INTERMEDIATE = [
    0.000999913, -0.00449967, 1.482, -1.57, 0.0036, 0.00289989, -0.00160009,
    0.0415001, 0.1279, -1.4808, -1.57, -0.00739986, 0.0151, -0.0624998,
]
EXPECTED_READY = [
    0.026899, 0.2612, -0.02709991, -1.5477003, 0.265, 0.0180999, -0.0614999,
    0.008999, -0.269, 0.02069998, -1.5567001, -0.254, -0.02309972, 0.06469989,
]
EXPECTED_NATURAL_HOME = [
    0.0, 0.0, 1.48, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, -1.48, 0.0, 0.0, 0.0, 0.0,
]


def _sweep_extrema(q0, q1, steps=20):
    geom = Geometry()
    max_x, min_z = -math.inf, math.inf
    for i in range(steps + 1):
        t = i / steps
        q = [a + (b - a) * t for a, b in zip(q0, q1)]
        pos = geom.positions(q)
        for link in ('grasper_L_Link', 'grasper_R_Link',
                     'display_hand_gripper_L_a_tip_Link', 'display_hand_gripper_R_a_tip_Link'):
            x, _, z = pos[link]
            max_x = max(max_x, x)
            min_z = min(min_z, z)
    return max_x, min_z


class WorkbenchKinematicsTests(unittest.TestCase):
    def test_official_constants_match_spec_and_driver_bounds(self):
        self.assertEqual(list(WORKBENCH_INTERMEDIATE_Q), EXPECTED_INTERMEDIATE)
        self.assertEqual(list(WORKBENCH_READY_Q), EXPECTED_READY)
        self.assertEqual(list(DEFAULT_NATURAL_HOME_Q), EXPECTED_NATURAL_HOME)
        for q in (WORKBENCH_INTERMEDIATE_Q, WORKBENCH_READY_Q, DEFAULT_NATURAL_HOME_Q):
            validated, dur = validate_movej(list(q), 4.0)
            self.assertEqual(len(validated), 14)
            self.assertEqual(dur, 4.0)

    def test_urdf_fk_sweep_confirms_workbench_clearance_both_ways(self):
        # Hanging -> intermediate stays parallel to table edge (x <= 0.05m).
        max_x_1, _ = _sweep_extrema(DEFAULT_NATURAL_HOME_Q, WORKBENCH_INTERMEDIATE_Q)
        self.assertLessEqual(max_x_1, 0.05)
        # Intermediate -> ready stays lifted above workbench (z >= -0.37m).
        _, min_z_2 = _sweep_extrema(WORKBENCH_INTERMEDIATE_Q, WORKBENCH_READY_Q)
        self.assertGreaterEqual(min_z_2, -0.37)
        # Inverse: ready -> intermediate clears workbench horizontally at height (z >= -0.37m).
        _, min_z_inv_1 = _sweep_extrema(WORKBENCH_READY_Q, WORKBENCH_INTERMEDIATE_Q)
        self.assertGreaterEqual(min_z_inv_1, -0.37)
        # Inverse: intermediate -> hanging drops straight down parallel to table edge (x <= 0.05m).
        max_x_inv_2, _ = _sweep_extrema(WORKBENCH_INTERMEDIATE_Q, DEFAULT_NATURAL_HOME_Q)
        self.assertLessEqual(max_x_inv_2, 0.05)

        ee_inter = arm_ee_positions(WORKBENCH_INTERMEDIATE_Q)
        ee_ready = arm_ee_positions(WORKBENCH_READY_Q)
        for side in ('left', 'right'):
            self.assertLessEqual(ee_inter[side]['grasper'][0], 0.05)
            self.assertGreaterEqual(ee_inter[side]['grasper'][2], -0.37)
            self.assertGreaterEqual(ee_ready[side]['grasper'][0], 0.30)
            self.assertGreaterEqual(ee_ready[side]['grasper'][2], -0.35)

    def test_raise_routing_decision_matrix(self):
        nominal = list(map(math.radians, NOMINAL_HOME))
        # Natural hanging and low postures -> 2 stages via WORKBENCH_INTERMEDIATE_Q.
        for q in (
            list(DEFAULT_NATURAL_HOME_Q),
            nominal,
            [0.0] * 14,
            [0.0, 0.0, 1.48, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, -1.48, -0.5, 0.0, 0.0, 0.0],
            # Asymmetric: left over workbench, right still hanging -> must stage safely.
            list(WORKBENCH_READY_Q[:7]) + list(DEFAULT_NATURAL_HOME_Q[7:]),
        ):
            self.assertTrue(needs_intermediate_for_raise(q))
            plan = plan_raise_to_workbench(q, 4.0)
            self.assertTrue(plan['routed_via_intermediate'])
            self.assertEqual(plan['stages_total'], 2)
            self.assertEqual(plan['stages'][0]['target_q'], list(WORKBENCH_INTERMEDIATE_Q))
            self.assertEqual(plan['stages'][1]['target_q'], list(WORKBENCH_READY_Q))

        # Already at _second_joint or already raised over workbench -> 1 stage directly to READY.
        for q in (
            list(WORKBENCH_INTERMEDIATE_Q),
            list(WORKBENCH_READY_Q),
            [0.3, 0.2, 0.0, -1.1, 0.0, 0.0, 0.0, 0.3, -0.2, 0.0, -1.1, 0.0, 0.0, 0.0],
            [-0.5, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0, -0.5, -0.2, 0.0, -1.5, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.3, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.3, -1.0, 0.0, 0.0, 0.0],
        ):
            self.assertFalse(needs_intermediate_for_raise(q))
            plan = plan_raise_to_workbench(q, 4.0)
            self.assertFalse(plan['routed_via_intermediate'])
            self.assertEqual(plan['stages_total'], 1)
            self.assertEqual(plan['stages'][0]['target_q'], list(WORKBENCH_READY_Q))

    def test_reset_routing_decision_matrix(self):
        home = list(DEFAULT_NATURAL_HOME_Q)
        # Raised/forward over workbench -> 2 stages via WORKBENCH_INTERMEDIATE_Q first.
        for q in (
            list(WORKBENCH_READY_Q),
            [0.3, 0.2, 0.0, -1.1, 0.0, 0.0, 0.0, 0.3, -0.2, 0.0, -1.1, 0.0, 0.0, 0.0],
            [-0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            # Asymmetric: only one arm over workbench -> must still clear via intermediate.
            list(WORKBENCH_READY_Q[:7]) + home[7:],
            home[:7] + list(WORKBENCH_READY_Q[7:]),
        ):
            self.assertTrue(needs_intermediate_for_reset(q, home))

        # Already hanging along sides, already at _second_joint, or within 1 deg -> 1 stage.
        for q in (
            home,
            [0.0, 0.0, 1.47, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.47, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.2, -0.3, 0.0, 0.0, 0.0, 0.0, 0.0, -1.2, -0.3, 0.0, 0.0, 0.0],
            list(WORKBENCH_INTERMEDIATE_Q),
            [0.0, 0.0, 1.48, -1.2, 0.0, 0.0, 0.0, 0.0, 0.0, -1.48, -1.2, 0.0, 0.0, 0.0],
            [0.0, 0.0, math.radians(6.36), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, math.radians(-6.31), 0.0, 0.0, 0.0, 0.0],
        ):
            self.assertFalse(needs_intermediate_for_reset(q, home))

    def test_reset_routing_accounts_for_both_current_and_target_postures(self):
        home = list(DEFAULT_NATURAL_HOME_Q)
        nominal = list(map(math.radians, NOMINAL_HOME))
        inter = list(WORKBENCH_INTERMEDIATE_Q)
        ready = list(WORKBENCH_READY_Q)
        work_high = [-0.5, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0, -0.5, -0.2, 0.0, -1.5, 0.0, 0.0, 0.0]
        work_low = [0.3, 0.2, 0.0, -1.1, 0.0, 0.0, 0.0, 0.3, -0.2, 0.0, -1.1, 0.0, 0.0, 0.0]
        low_fwd_elb = [0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0]
        low_fwd_pitch = [-0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        asym_l_ready_r_home = ready[:7] + home[7:]
        asym_l_home_r_ready = home[:7] + ready[7:]
        near_ready = list(ready)
        near_ready[0] += math.radians(0.5)

        with self.subTest(must_route='work_high_to_home'):
            self.assertTrue(needs_intermediate_for_reset(work_high, home))
            plan = plan_reset_stages({'current_q': work_high, 'target_q': home, 'duration_seconds': 8.0})
            self.assertTrue(plan['routed_via_intermediate'])
            self.assertTrue(plan['routed_via_high_retract'])
            self.assertEqual(plan['stages_total'], 3)
            self.assertEqual([s['target_q'] for s in plan['stages']],
                             [list(WORKBENCH_HIGH_RETRACT_Q), inter, home])

        # Must route via WORKBENCH_INTERMEDIATE_Q (2 stages):
        # - Hanging/low current -> forward/workbench target (e.g. home.json with WORKBENCH_READY_Q)
        # - Forward/workbench current -> hanging/low target
        # - Low-forward current -> hanging, workbench, or distinct low-forward target
        # - Asymmetric arm crossing between low and forward regions
        must_route = [
            ('home_to_ready', home, ready),
            ('nominal_to_ready', nominal, ready),
            ('zeros_to_ready', [0.0] * 14, ready),
            ('home_to_work_high', home, work_high),
            ('ready_to_home', ready, home),
            ('low_fwd_elb_to_home', low_fwd_elb, home),
            ('low_fwd_elb_to_ready', low_fwd_elb, ready),
            ('low_fwd_pitch_to_home', low_fwd_pitch, home),
            ('low_fwd_pitch_to_ready', low_fwd_pitch, ready),
            ('low_fwd_pitch_to_work_high', low_fwd_pitch, work_high),
            ('low_fwd_pitch_to_low_fwd_elb', low_fwd_pitch, low_fwd_elb),
            ('asym_to_ready', asym_l_ready_r_home, ready),
            ('asym_to_home', asym_l_ready_r_home, home),
            ('asym_swap', asym_l_ready_r_home, asym_l_home_r_ready),
        ]
        for label, cur, tgt in must_route:
            with self.subTest(must_route=label):
                self.assertTrue(needs_intermediate_for_reset(cur, tgt))
                plan = plan_reset_stages({'current_q': cur, 'target_q': tgt, 'duration_seconds': 8.0})
                self.assertTrue(plan['routed_via_intermediate'])
                self.assertEqual(plan['stages_total'], 2)
                self.assertEqual(plan['stages'][0]['target_q'], inter)
                self.assertEqual(plan['stages'][1]['target_q'], tgt)

        # Must stay 1 stage direct (no redundant swing):
        # - Already within 1 deg of target
        # - Hanging -> hanging (including existing unit test fixtures)
        # - Side-cleared (_second_joint) -> hanging or workbench target
        # - Any current -> _second_joint (already side-cleared target)
        # - High workbench -> high workbench
        must_direct = [
            ('near_ready_to_ready', near_ready, ready),
            ('home_to_home', home, home),
            ('point2_to_point1', [0.2] * 14, [0.1] * 14),
            ('inter_to_home', inter, home),
            ('inter_to_ready', inter, ready),
            ('home_to_inter', home, inter),
            ('ready_to_inter', ready, inter),
            ('low_fwd_to_inter', low_fwd_elb, inter),
            ('work_high_to_ready', work_high, ready),
            ('work_low_to_ready', work_low, ready),
            ('ready_to_work_high', ready, work_high),
        ]
        for label, cur, tgt in must_direct:
            with self.subTest(must_direct=label):
                self.assertFalse(needs_intermediate_for_reset(cur, tgt))
                plan = plan_reset_stages({'current_q': cur, 'target_q': tgt, 'duration_seconds': 8.0})
                self.assertFalse(plan['routed_via_intermediate'])
                self.assertEqual(plan['stages_total'], 1)
                self.assertEqual(plan['stages'][0]['target_q'], tgt)

    def test_validate_raise_time_bounds_and_types(self):
        self.assertEqual(validate_raise_time(2.0), 2.0)
        self.assertEqual(validate_raise_time(RAISE_TO_WORKBENCH_DEFAULT_TIME), 4.0)
        self.assertEqual(validate_raise_time(60), 60.0)
        for bad in (None, True, False, '4', 0, -1, 1.99, 60.01, math.nan, math.inf, -math.inf):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_raise_time(bad)


class ArmWorkbenchExecutionTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.home_path = Path(self.tmp.name) / 'home.json'
        self.callbacks = []
        self.callback_event = asyncio.Event()

        async def handle_complete(request):
            body = await request.json()
            self.callbacks.append(body)
            self.callback_event.set()
            return web.json_response({'ok': True, 'action_id': body['action_id']})

        self.reader = RobotReader(settings())
        pkt = info()
        pkt['data']['sw_version'] = 'TEST_FW'
        self.reader.accept_info(pkt)
        self.reader.ws = types.SimpleNamespace(closed=False)
        self.current_q = list(DEFAULT_NATURAL_HOME_Q) + [0.0, 0.0]
        self.current_dq = [0.0] * 16
        self.stamp = 100
        self.set_feedback(self.current_q)

        self.session = aiohttp.ClientSession(trust_env=False)
        self.adapter = Adapter(
            lambda *a: None,
            settings(
                enabled_cards=['joint_state', 'arm_control', 'move_head', 'gripper', 'pose', 'loco_servo_arm'],
                home_file=str(self.home_path),
            ),
            reader=self.reader,
            session=self.session,
        )
        self.app = web.Application()
        self.app.router.add_post('/mcp', self.adapter.rpc)
        self.app.router.add_get('/health', self.adapter.health)
        self.app.router.add_post('/api/acp/complete', handle_complete)
        self.runner = web.AppRunner(self.app)
        await self.runner.setup()
        self.server = await asyncio.get_running_loop().create_server(self.runner.server, '127.0.0.1', 0)
        self.base_url = 'http://127.0.0.1:' + str(self.server.sockets[0].getsockname()[1])

        self.patches = [
            patch.dict(os.environ, AGENT_CORE_URL=self.base_url),
            patch('completion.ARRIVAL_GRACE', 0.45),
            patch('completion.STABILITY_SECONDS', 0.04),
            patch('workbench.RAISE_TO_WORKBENCH_MIN_TIME', 0.05),
        ]
        for p in self.patches:
            p.start()
        self.pump_task = None
        self.sent_moves = []

    async def asyncTearDown(self):
        if self.pump_task:
            self.pump_task.cancel()
            await asyncio.gather(self.pump_task, return_exceptions=True)
        await self.adapter.motion.close()
        await self.adapter.head.close()
        for g in self.adapter.grippers.values():
            await g.close()
        await self.session.close()
        self.server.close()
        await self.server.wait_closed()
        await self.runner.cleanup()
        for p in reversed(self.patches):
            p.stop()

    def write_home(self, target_q=None, **updates):
        pose = {
            'schema': 'tron2-arms-reset-pose-v1',
            'scope': 'arms_only',
            'unit': 'rad',
            'joint_names': ARM_NAMES,
            'accid': 'DACH_TRON2A_TEST',
            'firmware': 'TEST_FW',
            'target_q': list(DEFAULT_NATURAL_HOME_Q if target_q is None else target_q),
            'head_policy': 'unchanged',
            'gripper_policy': 'unchanged',
            **updates,
        }
        self.home_path.write_text(json.dumps(pose))
        return hashlib.sha256(self.home_path.read_bytes()).hexdigest()

    def set_feedback(self, q, dq=None, names=None):
        self.current_q = list(q)
        self.current_dq = [0.0] * 16 if dq is None else list(dq)
        self.stamp += 1
        self.reader.joints = joint_state(joints(
            q=self.current_q, dq=self.current_dq,
            names=[] if names is None else names, timestamp=self.stamp,
        ))
        self.reader.joints_at = time.monotonic()
        self.reader.joints_received = time.time()
        self.reader.info_at = time.monotonic()

    def start_pump(self):
        async def run():
            while True:
                self.set_feedback(self.current_q, self.current_dq)
                await asyncio.sleep(0.015)
        self.pump_task = asyncio.create_task(run())

    async def mcp_call(self, name, **arguments):
        async with self.session.post(self.base_url + '/mcp', json={
            'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
            'params': {'name': name, 'arguments': arguments},
        }) as resp:
            body = await resp.json()
        result = body['result']
        return result['isError'], json.loads(result['content'][0]['text'])

    async def test_two_stage_raise_from_hanging_verifies_stage1_before_stage2_and_reports_once(self):
        events = []
        stage1_done = asyncio.Event()
        stage2_started = asyncio.Event()

        async def fake_send(q, duration):
            stage = len(self.sent_moves) + 1
            self.sent_moves.append((list(q), duration))
            events.append(('send', stage))
            if stage == 1:
                self.assertEqual(q, list(WORKBENCH_INTERMEDIATE_Q))
                self.assertEqual(duration, 0.1)
                # Transition feedback to Stage 1 target after a brief delay.
                async def reach_stage1():
                    await asyncio.sleep(0.05)
                    self.current_q = list(WORKBENCH_INTERMEDIATE_Q) + [0.0, 0.0]
                    stage1_done.set()
                asyncio.create_task(reach_stage1())
            elif stage == 2:
                self.assertTrue(stage1_done.is_set())
                self.assertEqual(q, list(WORKBENCH_READY_Q))
                self.assertEqual(duration, 0.1)
                stage2_started.set()
                self.current_q = list(WORKBENCH_READY_Q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()

        error, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertFalse(error)
        self.assertEqual(admission['action'], 'raise_to_workbench')
        self.assertTrue(admission['action_id'].startswith('tron2_arm_'))
        self.assertTrue(admission['routed_via_intermediate'])
        self.assertEqual(admission['stage'], 1)
        self.assertEqual(admission['stages_total'], 2)
        self.assertEqual(admission['target_pose'], 'workbench_ready')
        self.assertEqual(admission['stage_target_pose'], 'workbench_intermediate')
        self.assertFalse(admission['arrival_verified'])
        self.assertEqual(admission['completion_protocol'], 'acp')
        # Stage 2 must NOT have been sent yet while Stage 1 is still moving/verifying.
        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(self.callbacks, [])

        # Inspect arm_control.info and /health.arm_motion during Stage 1.
        err_info, info_stage1 = await self.mcp_call('arm_control', action='info')
        self.assertFalse(err_info)
        self.assertEqual(info_stage1['motion']['stage'], 1)
        self.assertEqual(info_stage1['motion']['stages_total'], 2)
        self.assertTrue(info_stage1['motion']['routed_via_intermediate'])
        self.assertEqual(info_stage1['motion']['target_pose'], 'workbench_ready')

        await asyncio.wait_for(stage2_started.wait(), 2.0)
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

        self.assertEqual(events, [('send', 1), ('send', 2)])
        self.assertEqual(len(self.callbacks), 1)
        cb = self.callbacks[0]
        self.assertEqual(cb['tool'], 'arm_control')
        self.assertEqual(cb['action_id'], admission['action_id'])
        self.assertEqual(cb['status'], 'completed')
        self.assertTrue(cb['result']['arrival_verified'])
        self.assertTrue(cb['result']['routed_via_intermediate'])
        self.assertEqual(cb['result']['stage'], 2)
        self.assertEqual(cb['result']['completed_stages'], 2)
        self.assertEqual(cb['result']['stages_total'], 2)
        self.assertEqual(cb['result']['target_pose'], 'workbench_ready')
        self.assertIsNone(self.adapter.motion.active)

    async def test_one_stage_raise_from_intermediate_and_over_workbench_skips_stage1(self):
        for label, start_q in (
            ('at_intermediate', list(WORKBENCH_INTERMEDIATE_Q)),
            ('already_over_workbench', list(WORKBENCH_READY_Q)),
            ('over_workbench_offset', [0.1, 0.2, 0.1, -1.4, 0.0, 0.0, 0.0, 0.1, -0.2, -0.1, -1.4, 0.0, 0.0, 0.0]),
        ):
            with self.subTest(label=label):
                self.sent_moves.clear()
                self.callbacks.clear()
                self.callback_event.clear()
                self.set_feedback(start_q + [0.0, 0.0])

                async def fake_send(q, duration):
                    self.sent_moves.append((list(q), duration))
                    self.current_q = list(q) + [0.0, 0.0]
                    return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

                self.reader.send_movej = AsyncMock(side_effect=fake_send)
                if self.pump_task is None:
                    self.start_pump()
                error, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
                self.assertFalse(error)
                self.assertFalse(admission['routed_via_intermediate'])
                self.assertEqual(admission['stages_total'], 1)
                self.assertEqual(admission['stage'], 1)
                self.assertEqual(admission['target_pose'], 'workbench_ready')
                await asyncio.wait_for(self.callback_event.wait(), 2.0)
                await self.adapter.motion.task
                self.assertEqual(len(self.sent_moves), 1)
                self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_READY_Q))
                self.assertEqual(self.callbacks[0]['status'], 'completed')
                self.assertFalse(self.callbacks[0]['result']['routed_via_intermediate'])
                self.assertIsNone(self.adapter.motion.active)

    async def test_two_stage_reset_from_workbench_uses_valid_home_file_and_preserves_sha(self):
        custom_home = list(DEFAULT_NATURAL_HOME_Q)
        custom_home[2] = 1.45
        custom_home[9] = -1.45
        digest = self.write_home(target_q=custom_home)
        raw_before = self.home_path.read_bytes()
        self.set_feedback(list(WORKBENCH_READY_Q) + [0.0, 0.0])

        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            self.current_q = list(q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()
        with patch('workbench.duration_for_change', return_value=0.1):
            error, admission = await self.mcp_call('arm_control', action='reset')
        self.assertFalse(error)
        self.assertTrue(admission['routed_via_intermediate'])
        self.assertEqual(admission['stages_total'], 2)
        self.assertEqual(admission['stage'], 1)
        self.assertEqual(admission['home_source'], 'home_file')
        self.assertEqual(admission['pose_sha256'], digest)
        self.assertFalse(admission['reset_verified'])
        self.assertIsNone(admission['at_home'])

        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

        self.assertEqual(len(self.sent_moves), 2)
        self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_INTERMEDIATE_Q))
        self.assertEqual(self.sent_moves[1][0], custom_home)
        self.assertEqual(len(self.callbacks), 1)
        cb = self.callbacks[0]
        self.assertEqual(cb['tool'], 'arm_control')
        self.assertEqual(cb['action_id'], admission['action_id'])
        self.assertEqual(cb['status'], 'completed')
        self.assertTrue(cb['result']['reset_verified'])
        self.assertTrue(cb['result']['at_home'])
        self.assertTrue(cb['result']['routed_via_intermediate'])
        self.assertEqual(cb['result']['home_source'], 'home_file')
        self.assertEqual(cb['result']['pose_sha256'], digest)
        self.assertEqual(self.home_path.read_bytes(), raw_before)
        self.assertIsNone(self.adapter.motion.active)

    async def test_two_stage_reset_missing_home_falls_back_to_dach_builtin_and_clears_workbench(self):
        # Ensure home.json does not exist.
        self.assertFalse(self.home_path.exists())
        self.set_feedback(list(WORKBENCH_READY_Q) + [0.0, 0.0])

        # Verify arm_control.info exposes configured=false, fallback_available=true,
        # while pose.info() stays strict (fallback_available=false, no builtin home_source).
        err, info_data = await self.mcp_call('arm_control', action='info')
        self.assertFalse(err)
        self.assertFalse(info_data['home']['configured'])
        self.assertTrue(info_data['home']['fallback_available'])
        self.assertEqual(info_data['home']['home_source'], 'builtin_dach_default')
        pose_info = self.adapter.pose.info()
        self.assertFalse(pose_info['home']['configured'])
        self.assertFalse(pose_info['home']['fallback_available'])
        self.assertNotIn('home_source', pose_info['home'])

        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            self.current_q = list(q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()
        with patch('workbench.duration_for_change', return_value=0.1):
            error, admission = await self.mcp_call('arm_control', action='reset')
        self.assertFalse(error)
        self.assertTrue(admission['routed_via_intermediate'])
        self.assertEqual(admission['stages_total'], 2)
        self.assertEqual(admission['home_source'], 'builtin_dach_default')
        self.assertNotIn('pose_sha256', admission)

        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

        self.assertEqual(len(self.sent_moves), 2)
        self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_INTERMEDIATE_Q))
        self.assertEqual(self.sent_moves[1][0], list(DEFAULT_NATURAL_HOME_Q))
        cb = self.callbacks[0]
        self.assertEqual(cb['status'], 'completed')
        self.assertTrue(cb['result']['reset_verified'])
        self.assertTrue(cb['result']['at_home'])
        self.assertEqual(cb['result']['home_source'], 'builtin_dach_default')
        self.assertNotIn('pose_sha256', cb['result'])

    async def test_one_stage_reset_from_hanging_and_from_intermediate(self):
        self.write_home()
        for label, start_q in (
            ('already_hanging', [0.0, 0.0, 1.3, -0.2, 0.0, 0.0, 0.0, 0.0, 0.0, -1.3, -0.2, 0.0, 0.0, 0.0]),
            ('at_intermediate', list(WORKBENCH_INTERMEDIATE_Q)),
        ):
            with self.subTest(label=label):
                self.sent_moves.clear()
                self.callbacks.clear()
                self.callback_event.clear()
                self.set_feedback(start_q + [0.0, 0.0])

                async def fake_send(q, duration):
                    self.sent_moves.append((list(q), duration))
                    self.current_q = list(q) + [0.0, 0.0]
                    return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

                self.reader.send_movej = AsyncMock(side_effect=fake_send)
                if self.pump_task is None:
                    self.start_pump()
                with patch('reset.duration_for_change', return_value=0.1):
                    error, admission = await self.mcp_call('arm_control', action='reset')
                self.assertFalse(error)
                self.assertFalse(admission['routed_via_intermediate'])
                self.assertEqual(admission['stages_total'], 1)
                await asyncio.wait_for(self.callback_event.wait(), 2.0)
                await self.adapter.motion.task
                self.assertEqual(len(self.sent_moves), 1)
                self.assertEqual(self.sent_moves[0][0], list(DEFAULT_NATURAL_HOME_Q))
                self.assertEqual(self.callbacks[0]['status'], 'completed')
                self.assertTrue(self.callbacks[0]['result']['at_home'])

    async def test_stage1_failures_never_send_stage2_and_retain_safety_lock(self):
        # 1) Stage 1 arrival timeout (never moves to intermediate)
        async def send_no_motion(q, duration):
            self.sent_moves.append((list(q), duration))
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=send_no_motion)
        self.start_pump()
        error, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertFalse(error)
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task
        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(len(self.callbacks), 1)
        self.assertEqual(self.callbacks[0]['status'], 'error')
        self.assertFalse(self.callbacks[0]['result']['arrival_verified'])
        self.assertTrue(self.callbacks[0]['result']['motion_may_continue'])
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')
        # Subsequent motion must be blocked while lock is retained.
        err2, blocked = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertTrue(err2)
        self.assertFalse(blocked['motion_sent'])
        self.assertEqual(len(self.sent_moves), 1)

    async def test_stage1_unknown_ack_never_sends_stage2_and_retains_lock(self):
        self.reader.send_movej = AsyncMock(side_effect=MoveError('MoveJ ACK timeout', True))
        error, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertFalse(error)
        self.assertEqual(admission['status'], 'ack_unverified')
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task
        self.assertEqual(self.reader.send_movej.await_count, 1)
        self.assertEqual(self.callbacks[0]['status'], 'error')
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_stage1_vendor_rejection_creates_no_lock_or_callback(self):
        self.reader.send_movej = AsyncMock(side_effect=MoveError('Vendor rejected', True, 'vendor_rejected'))
        error, result = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertTrue(error)
        self.assertEqual(self.reader.send_movej.await_count, 1)
        self.assertIsNone(self.adapter.motion.active)
        self.assertEqual(self.callbacks, [])

    async def test_stage1_feedback_loss_disconnect_never_sends_stage2(self):
        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        error, _ = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.2)
        self.assertFalse(error)
        self.reader.disconnect('ws_drop')
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task
        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(self.callbacks[0]['status'], 'error')
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_lifecycle_stop_during_stage1_prevents_stage2_and_retains_lock(self):
        for action, start_q in (
            ('raise_to_workbench', list(DEFAULT_NATURAL_HOME_Q)),
            ('reset', list(WORKBENCH_READY_Q)),
        ):
            with self.subTest(action=action):
                self.adapter.motion.active = None
                self.sent_moves.clear()
                self.callbacks.clear()
                self.callback_event.clear()
                self.set_feedback(start_q + [0.0, 0.0])

                async def fake_send(q, duration):
                    self.sent_moves.append((list(q), duration))
                    return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

                self.reader.send_movej = AsyncMock(side_effect=fake_send)
                if self.pump_task is None:
                    self.start_pump()
                with patch('workbench.duration_for_change', return_value=0.3):
                    kwargs = {'time': 0.3} if action == 'raise_to_workbench' else {}
                    error, _ = await self.mcp_call('arm_control', action=action, **kwargs)
                self.assertFalse(error)
                err_stop, stop_resp = await self.mcp_call('arm_control', action='stop')
                self.assertFalse(err_stop)
                self.assertTrue(stop_resp['lifecycle_only'])
                self.assertFalse(stop_resp['motion_sent'])
                self.assertTrue(stop_resp['cancel_requested'])

                await asyncio.wait_for(self.callback_event.wait(), 2.0)
                await self.adapter.motion.task
                self.assertEqual(len(self.sent_moves), 1)
                self.assertEqual(len(self.callbacks), 1)
                cb = self.callbacks[0]
                self.assertEqual(cb['status'], 'error')
                self.assertFalse(cb['result']['arrival_verified'])
                self.assertTrue(cb['result']['motion_may_continue'])
                if action == 'reset':
                    self.assertFalse(cb['result']['reset_verified'])
                    self.assertIsNone(cb['result']['at_home'])
                self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')
                # Repeating start/stop never clears blocked_requires_operator_check.
                await self.mcp_call('arm_control', action='start')
                await self.mcp_call('arm_control', action='stop')
                self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_shutdown_during_stage1_prevents_stage2_and_reports_error(self):
        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        error, _ = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.5)
        self.assertFalse(error)
        await self.adapter.motion.close()
        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(len(self.callbacks), 1)
        self.assertEqual(self.callbacks[0]['status'], 'error')
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_readiness_loss_between_stage1_and_stage2_blocks_stage2(self):
        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            self.current_q = list(q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        orig_wait = self.adapter.motion.wait_for_arrival

        async def wait_then_drop_readiness(job):
            res = await orig_wait(job)
            # Flip compliant_enable=True right before Stage 2 is dispatched.
            self.reader.info['compliant_enable'] = True
            return res

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()
        with patch.object(self.adapter.motion, 'wait_for_arrival', side_effect=wait_then_drop_readiness):
            error, _ = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
            self.assertFalse(error)
            await asyncio.wait_for(self.callback_event.wait(), 2.0)
            await self.adapter.motion.task

        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(self.callbacks[0]['status'], 'error')
        self.assertEqual(self.callbacks[0]['result']['completed_stages'], 1)
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_stage2_failure_reports_single_acp_error_and_retains_lock(self):
        async def fail_stage2(q, duration):
            self.sent_moves.append((list(q), duration))
            if len(self.sent_moves) == 1:
                self.current_q = list(q) + [0.0, 0.0]
                return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}
            raise MoveError('Stage 2 vendor rejected', True, 'vendor_rejected')

        self.reader.send_movej = AsyncMock(side_effect=fail_stage2)
        self.start_pump()
        error, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertFalse(error)
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task
        self.assertEqual(len(self.sent_moves), 2)
        self.assertEqual(len(self.callbacks), 1)
        cb = self.callbacks[0]
        self.assertEqual(cb['action_id'], admission['action_id'])
        self.assertEqual(cb['status'], 'error')
        self.assertFalse(cb['result']['arrival_verified'])
        self.assertEqual(cb['result']['stage'], 2)
        self.assertEqual(cb['result']['completed_stages'], 1)
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_corrupt_oversize_mismatch_home_strictly_rejected_and_pose_still_requires_home_file(self):
        self.reader.send_movej = AsyncMock(return_value={'status': 'accepted', 'motion_sent': True})
        # Missing home.json: pose.plan must STILL strictly reject!
        self.assertFalse(self.home_path.exists())
        with self.assertRaises(ValueError):
            self.adapter.pose.plan({'pose': 'salute'})
        self.reader.send_movej.assert_not_awaited()

        # Corrupt JSON
        self.home_path.write_text('{bad json')
        err, res = await self.mcp_call('arm_control', action='reset')
        self.assertTrue(err)
        self.assertFalse(res['motion_sent'])

        # Oversize (>16384 bytes)
        self.home_path.write_text(' ' * 16385)
        err, res = await self.mcp_call('arm_control', action='reset')
        self.assertTrue(err)
        self.assertFalse(res['motion_sent'])

        # Broken symlink must never silently fall back
        self.home_path.unlink()
        self.home_path.symlink_to(Path(self.tmp.name) / 'nonexistent_target.json')
        err, res = await self.mcp_call('arm_control', action='reset')
        self.assertTrue(err)
        self.assertFalse(res['motion_sent'])
        self.home_path.unlink()

        # Identity / firmware mismatch
        for bad_updates in ({'accid': 'OTHER_BOT'}, {'firmware': 'OTHER_FW'}, {'unit': 'deg'}):
            self.write_home(**bad_updates)
            err, res = await self.mcp_call('arm_control', action='reset')
            self.assertTrue(err)
            self.assertFalse(res['motion_sent'])

        # Non-DACH (WF) with missing home.json must reject fallback!
        self.home_path.unlink()
        wf_reader = RobotReader(settings(serial='WF_TRON2A_TEST'))
        wf_pkt = info('WF_TRON2A_TEST')
        wf_reader.accept_info(wf_pkt)
        wf_reader.ws = types.SimpleNamespace(closed=False)
        wf_reader.joints = joint_state(joints(q=[0.0] * 10, dq=[0.0] * 10, tau=[0.0] * 10))
        wf_reader.joints_at = time.monotonic()
        wf_reader.joints_received = time.time()
        wf_adapter = Adapter(lambda *a: None, settings(enabled_cards=['arm_control'], home_file=str(self.home_path)), reader=wf_reader)
        wf_info = wf_adapter.call('arm_control', {'action': 'info'})
        self.assertFalse(wf_info['home']['configured'])
        self.assertFalse(wf_info['home']['fallback_available'])
        with self.assertRaises(ValueError):
            wf_adapter.call('arm_control', {'action': 'reset'})
        with self.assertRaises(ValueError):
            wf_adapter.call('arm_control', {'action': 'raise_to_workbench'})
        self.reader.send_movej.assert_not_awaited()

    async def test_raise_enforces_motion_readiness_time_validation_conflicts_and_preempt(self):
        self.reader.send_movej = AsyncMock(return_value={'status': 'accepted', 'motion_sent': True})
        self.adapter.arm_servo.preempt = AsyncMock()

        # Invalid time values (use real 2.0 minimum)
        with patch('workbench.RAISE_TO_WORKBENCH_MIN_TIME', 2.0):
            for bad_time in (0, 1.9, 60.1, True, '4', None, math.nan, math.inf):
                with self.subTest(bad_time=bad_time):
                    err, res = await self.mcp_call('arm_control', action='raise_to_workbench', time=bad_time)
                    self.assertTrue(err)
                    self.assertFalse(res['motion_sent'])
        self.adapter.arm_servo.preempt.assert_not_awaited()

        # Motion readiness failures
        for bad_state in (
            {'working_mode': 'controller_mode'},
            {'working_mode_valid': False},
            {'collision_enable': False},
            {'collision_enable_valid': False},
            {'compliant_enable': True},
            {'compliant_enable_valid': False},
        ):
            with self.subTest(bad_state=bad_state):
                saved = dict(self.reader.info)
                self.reader.info.update(bad_state)
                try:
                    err, res = await self.mcp_call('arm_control', action='raise_to_workbench', time=4.0)
                    self.assertTrue(err)
                    self.assertFalse(res['motion_sent'])
                finally:
                    self.reader.info = saved
        self.adapter.arm_servo.preempt.assert_not_awaited()

        # Stale joint feedback rejected
        self.reader.joints_at = time.monotonic() - 10
        err, res = await self.mcp_call('arm_control', action='raise_to_workbench', time=4.0)
        self.assertTrue(err)
        self.assertFalse(res['motion_sent'])
        self.set_feedback(list(WORKBENCH_INTERMEDIATE_Q) + [0.0, 0.0])

        # Head busy conflict rejected (motion_sent=False, no MoveJ sent)
        self.adapter.head.active = {'action_id': 'head-busy', 'state': 'moving'}
        err, res = await self.mcp_call('arm_control', action='raise_to_workbench', time=4.0)
        self.assertTrue(err)
        self.assertFalse(res['motion_sent'])
        self.reader.send_movej.assert_not_awaited()
        self.adapter.head.active = None
        self.adapter.arm_servo.preempt.reset_mock()

        # Valid call preempts loco_servo_arm and dispatches
        self.start_pump()
        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            self.current_q = list(q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}
        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        err, admission = await self.mcp_call('arm_control', action='raise_to_workbench', time=0.1)
        self.assertFalse(err)
        self.adapter.arm_servo.preempt.assert_awaited_once()
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

    async def test_named_reversed_feedback_routes_correctly(self):
        self.set_feedback(
            list(reversed(list(WORKBENCH_READY_Q) + [0.0, 0.0])),
            names=list(reversed(JOINT_NAMES)),
        )
        # Reversed feedback represents WORKBENCH_READY_Q -> raise is 1 stage, reset is 2 stages!
        raise_plan = self.adapter.call('arm_control', {'action': 'raise_to_workbench', 'time': 4.0})
        self.assertFalse(raise_plan['routed_via_intermediate'])
        self.assertEqual(raise_plan['stages_total'], 1)
        reset_plan = self.adapter.call('arm_control', {'action': 'reset'})
        self.assertTrue(reset_plan['routed_via_intermediate'])
        self.assertEqual(reset_plan['stages_total'], 2)

    async def test_two_stage_reset_from_hanging_to_forward_home_json_routes_via_intermediate(self):
        # PR #852 safety regression: a valid home.json storing a forward/raised
        # target_q (e.g. WORKBENCH_READY_Q) invoked while arms hang naturally
        # must route through WORKBENCH_INTERMEDIATE_Q first rather than sweeping
        # directly into the workbench.
        digest = self.write_home(target_q=list(WORKBENCH_READY_Q))
        raw_before = self.home_path.read_bytes()
        self.set_feedback(list(DEFAULT_NATURAL_HOME_Q) + [0.0, 0.0])

        stage1_done = asyncio.Event()

        async def fake_send(q, duration):
            stage = len(self.sent_moves) + 1
            self.sent_moves.append((list(q), duration))
            if stage == 1:
                self.assertEqual(q, list(WORKBENCH_INTERMEDIATE_Q))
                async def reach_stage1():
                    await asyncio.sleep(0.05)
                    self.current_q = list(WORKBENCH_INTERMEDIATE_Q) + [0.0, 0.0]
                    stage1_done.set()
                asyncio.create_task(reach_stage1())
            elif stage == 2:
                self.assertTrue(stage1_done.is_set())
                self.assertEqual(q, list(WORKBENCH_READY_Q))
                self.current_q = list(WORKBENCH_READY_Q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()
        with patch('workbench.duration_for_change', return_value=0.1):
            error, admission = await self.mcp_call('arm_control', action='reset')
        self.assertFalse(error)
        self.assertTrue(admission['routed_via_intermediate'])
        self.assertEqual(admission['stages_total'], 2)
        self.assertEqual(admission['stage'], 1)
        self.assertEqual(admission['stage_target_pose'], 'workbench_intermediate')
        self.assertEqual(admission['home_source'], 'home_file')
        self.assertEqual(admission['pose_sha256'], digest)
        self.assertFalse(admission['reset_verified'])
        self.assertIsNone(admission['at_home'])
        self.assertEqual(len(self.sent_moves), 1)

        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

        self.assertEqual(len(self.sent_moves), 2)
        self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_INTERMEDIATE_Q))
        self.assertEqual(self.sent_moves[1][0], list(WORKBENCH_READY_Q))
        self.assertEqual(len(self.callbacks), 1)
        cb = self.callbacks[0]
        self.assertEqual(cb['action_id'], admission['action_id'])
        self.assertEqual(cb['tool'], 'arm_control')
        self.assertEqual(cb['status'], 'completed')
        self.assertTrue(cb['result']['reset_verified'])
        self.assertTrue(cb['result']['at_home'])
        self.assertTrue(cb['result']['routed_via_intermediate'])
        self.assertEqual(cb['result']['stage'], 2)
        self.assertEqual(cb['result']['completed_stages'], 2)
        self.assertEqual(cb['result']['pose_sha256'], digest)
        self.assertEqual(self.home_path.read_bytes(), raw_before)
        self.assertIsNone(self.adapter.motion.active)

    async def test_two_stage_reset_from_hanging_to_forward_home_json_stage1_failure_blocks_stage2(self):
        self.write_home(target_q=list(WORKBENCH_READY_Q))
        self.set_feedback(list(DEFAULT_NATURAL_HOME_Q) + [0.0, 0.0])

        async def send_no_motion(q, duration):
            self.sent_moves.append((list(q), duration))
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=send_no_motion)
        self.start_pump()
        with patch('workbench.duration_for_change', return_value=0.1):
            error, admission = await self.mcp_call('arm_control', action='reset')
        self.assertFalse(error)
        self.assertTrue(admission['routed_via_intermediate'])
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task

        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_INTERMEDIATE_Q))
        self.assertEqual(len(self.callbacks), 1)
        cb = self.callbacks[0]
        self.assertEqual(cb['action_id'], admission['action_id'])
        self.assertEqual(cb['status'], 'error')
        self.assertFalse(cb['result']['arrival_verified'])
        self.assertFalse(cb['result']['reset_verified'])
        self.assertIsNone(cb['result']['at_home'])
        self.assertTrue(cb['result']['motion_may_continue'])
        self.assertEqual(self.adapter.motion.active['state'], 'blocked_requires_operator_check')

    async def test_one_stage_reset_when_both_current_and_home_json_are_over_workbench(self):
        self.write_home(target_q=list(WORKBENCH_READY_Q))
        work_high = [-0.5, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0, -0.5, -0.2, 0.0, -1.5, 0.0, 0.0, 0.0]
        self.set_feedback(work_high + [0.0, 0.0])

        async def fake_send(q, duration):
            self.sent_moves.append((list(q), duration))
            self.current_q = list(q) + [0.0, 0.0]
            return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

        self.reader.send_movej = AsyncMock(side_effect=fake_send)
        self.start_pump()
        with patch('reset.duration_for_change', return_value=0.1):
            error, admission = await self.mcp_call('arm_control', action='reset')
        self.assertFalse(error)
        self.assertFalse(admission['routed_via_intermediate'])
        self.assertEqual(admission['stages_total'], 1)
        await asyncio.wait_for(self.callback_event.wait(), 2.0)
        await self.adapter.motion.task
        self.assertEqual(len(self.sent_moves), 1)
        self.assertEqual(self.sent_moves[0][0], list(WORKBENCH_READY_Q))
        self.assertEqual(self.callbacks[0]['status'], 'completed')
        self.assertTrue(self.callbacks[0]['result']['at_home'])
        self.assertIsNone(self.adapter.motion.active)

    async def test_non_upper_limb_valid_home_reset_skips_dach_workbench_routing(self):
        # An unidentified (mode='unknown') 16-joint robot with a valid matching
        # home.json must keep direct 1-stage reset and never evaluate DACH FK or
        # send DACH WORKBENCH_INTERMEDIATE_Q.
        unknown_serial = 'CUSTOM_ARM_001'
        unknown_reader = RobotReader(settings(serial=unknown_serial))
        pkt = info(unknown_serial)
        pkt['data']['sw_version'] = 'TEST_FW'
        unknown_reader.accept_info(pkt)
        self.assertEqual(unknown_reader.configuration.get('mode'), 'unknown')
        unknown_reader.ws = types.SimpleNamespace(closed=False)
        unknown_home = Path(self.tmp.name) / 'unknown_home.json'

        def write_unknown_home(target_q):
            pose = {
                'schema': 'tron2-arms-reset-pose-v1',
                'scope': 'arms_only',
                'unit': 'rad',
                'joint_names': ARM_NAMES,
                'accid': unknown_serial,
                'firmware': 'TEST_FW',
                'target_q': list(target_q),
                'head_policy': 'unchanged',
                'gripper_policy': 'unchanged',
            }
            unknown_home.write_text(json.dumps(pose))
            return hashlib.sha256(unknown_home.read_bytes()).hexdigest()

        unknown_adapter = Adapter(
            lambda *a: None,
            settings(enabled_cards=['joint_state', 'arm_control'], home_file=str(unknown_home)),
            reader=unknown_reader,
            session=self.session,
        )
        try:
            for label, start_q, target_q in (
                ('ready_to_hanging', list(WORKBENCH_READY_Q), list(DEFAULT_NATURAL_HOME_Q)),
                ('hanging_to_ready', list(DEFAULT_NATURAL_HOME_Q), list(WORKBENCH_READY_Q)),
            ):
                with self.subTest(case=label):
                    digest = write_unknown_home(target_q)
                    sent = []
                    cur = list(start_q) + [0.0, 0.0]
                    stamp = 200

                    def push_fb(q):
                        nonlocal stamp
                        stamp += 1
                        unknown_reader.joints = joint_state(joints(q=q, dq=[0.0] * 16, timestamp=stamp))
                        unknown_reader.joints_at = time.monotonic()
                        unknown_reader.joints_received = time.time()
                        unknown_reader.info_at = time.monotonic()

                    push_fb(cur)

                    async def fake_send(q, duration):
                        nonlocal cur
                        sent.append((list(q), duration))
                        cur = list(q) + [0.0, 0.0]
                        return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

                    unknown_reader.send_movej = AsyncMock(side_effect=fake_send)
                    self.callbacks.clear()
                    self.callback_event.clear()

                    async def pump_unknown():
                        while True:
                            push_fb(cur)
                            await asyncio.sleep(0.015)

                    pumper = asyncio.create_task(pump_unknown())
                    try:
                        with patch('workbench.needs_intermediate_for_reset') as routing_check, \
                                patch('reset.duration_for_change', return_value=0.1):
                            admission = await unknown_adapter.execute_tool('arm_control', {'action': 'reset'})
                            routing_check.assert_not_called()
                        self.assertFalse(admission['routed_via_intermediate'])
                        self.assertEqual(admission['stages_total'], 1)
                        self.assertEqual(admission['pose_sha256'], digest)
                        await asyncio.wait_for(self.callback_event.wait(), 2.0)
                        await unknown_adapter.motion.task
                    finally:
                        pumper.cancel()
                        await asyncio.gather(pumper, return_exceptions=True)

                    self.assertEqual(len(sent), 1)
                    self.assertEqual(sent[0][0], target_q)
                    self.assertNotEqual(sent[0][0], list(WORKBENCH_INTERMEDIATE_Q))
                    cb = self.callbacks[0]
                    self.assertEqual(cb['status'], 'completed')
                    self.assertTrue(cb['result']['reset_verified'])
                    self.assertTrue(cb['result']['at_home'])
                    self.assertFalse(cb['result']['routed_via_intermediate'])
                    self.assertEqual(cb['result']['pose_sha256'], digest)
                    self.assertIsNone(unknown_adapter.motion.active)
        finally:
            await unknown_adapter.motion.close()

    async def test_schema_contract_and_head_timeout_isolation(self):
        tools = {t['name']: t for t in self.adapter.tools()}
        arm = tools['arm_control']['inputSchema']
        self.assertEqual(arm['properties']['action']['enum'], ['move', 'raise_to_workbench', 'reset', 'reset_to_work'])
        self.assertEqual(arm['properties']['time']['minimum'], 0.1)
        self.assertEqual(arm['properties']['time']['maximum'], 60)
        self.assertEqual(arm['properties']['time']['default'], 8.0)
        self.assertEqual(arm['allOf'], [
            {
                'if': {'properties': {'action': {'const': 'raise_to_workbench'}}, 'required': ['action']},
                'then': {'properties': {'time': {'minimum': 2.0, 'default': 4.0}}},
            },
        ])
        self.assertEqual(arm['x-completion'], {'actions': ['move', 'raise_to_workbench', 'reset', 'reset_to_work'], 'timeout': ARM_ACP_TIMEOUT})
        self.assertEqual(ARM_ACP_TIMEOUT, 200)
        self.assertEqual(arm['x-resource'], ['arm_l', 'arm_r'])
        self.assertEqual(set(arm['x-action-params']), {'move', 'raise_to_workbench', 'reset', 'reset_to_work'})
        self.assertEqual(arm['x-action-params']['raise_to_workbench']['params'], ['time'])
        # move_head keeps its untouched 120s ACP timeout.
        self.assertEqual(tools['move_head']['inputSchema']['x-completion'], {'timeout': ACP_TIMEOUT})
        self.assertEqual(ACP_TIMEOUT, 120)


if __name__ == '__main__':
    unittest.main()
