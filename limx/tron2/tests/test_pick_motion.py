"""No sockets: drive the real request routing with correlated synthetic replies."""
import asyncio
import json
import math
import time
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch

import aiohttp

from pick_place import motion
from pose import NOMINAL_HOME
from state import joint_state
from vendor import MoveError, RobotReader

CLAW = 'request_set_limx_2fclaw_cmd'
POSE = 'request_get_move_pose'
MOVE = 'request_movep'
Q = [.026899, .2612, -.02709991, -1.5477003, .265, .0180999, -.0614999,
     .008999, -.269, .02069998, -1.5567001, -.254, -.02309972, .06469989]
CFG = dict(accid='DACH_TRON2A_TEST', firmware='test-fw', arm='left', observation_q=Q,
           open_mm=85, close_mm=0, speed=15, force=30, table_z_min_m=-.46)
START = [.42, .26, .32, 1., 0., 0., 0.]
RIGHT = [.42, -.26, .32, 1., 0., 0., 0.]
PICK = [.45, .26, .30, *START[3:]]
STEPS = [('descend', PICK), ('close', 'close'), ('up', [.45, .26, .32, *START[3:]]),
         ('turn', [.45, .26, .32, math.cos(.22), math.sin(.22), 0., 0.]),
         ('place', [.47, .26, .30, *START[3:]]), ('open', 'open'), ('back', START)]
RIGHT_STEPS = [('descend', [.42, -.26, .31, *RIGHT[3:]]), ('close', 'close'),
               ('place', [.43, -.26, .31, *RIGHT[3:]]), ('open', 'open'), ('back', RIGHT)]


class FakeSocket:
    closed = False
    now = 0.
    stamp = 0
    opening = 0
    jaw_side = 'left'
    velocity = 0
    freeze = None
    fault = None

    def __init__(self, reader):
        self.reader = reader
        self.q = list(map(math.radians, NOMINAL_HOME))
        self.pos = [.42, .26, .32, 0, 1, 0, 0, .42, -.26, .32, 0, 1, 0, 0]
        self.tick()

    def tick(self):
        self.stamp += 1
        r = self.reader
        r.joints = joint_state(dict(result='success', q=self.q+[0, 0], dq=[self.velocity]+[0]*15,
                                    timestamp=1 if self.freeze == 'joint' else self.stamp))
        r.joints_at = r.info_at = time.monotonic()
        r.joints_received = time.time()

    async def sleep(self, delay):
        self.now += delay
        self.tick()
        await asyncio.sleep(0)

    async def receive(self):
        return SimpleNamespace(type=aiohttp.WSMsgType.TEXT, data=json.dumps(self.reply))

    async def send_json(self, msg):
        title, data = msg['title'], msg['data']
        result = {'result': 'success'}
        if title == POSE:
            result.update(left_position=self.pos[:3], left_quat=self.pos[3:7],
                          right_position=self.pos[7:10], right_quat=self.pos[10:])
        elif title == 'request_get_limx_2fclaw_state':
            # Report only the selected jaw: reading the opposite one must fail.
            result.update(timestamp=1 if self.freeze == 'jaw' else self.stamp)
            result.update({self.jaw_side + '_speed': 0, self.jaw_side + '_force': 0,
                           self.jaw_side + '_opening': self.opening})
        else:
            self.reader.commands.append(msg)
            if title == 'request_movej':
                self.q = data['joint']
            elif title == MOVE:
                self.pos = data['pos']
            elif title == CLAW:
                if self.freeze != 'opening':
                    self.opening = max(8, data[self.jaw_side + '_opening'])  # Contact short of closed.
            else:
                raise AssertionError(title)
        self.reply = dict(msg, title=title.replace('request_', 'response_'), data=result)
        if self.fault:
            self.fault(title, self.reply)
        await self.reader.receive(self, time.monotonic() + 1)


@contextmanager
def fake_robot():
    reader = RobotReader(dict(serial=CFG['accid'], poll_interval_seconds=.1,
                              response_timeout_seconds=.05, stale_after_seconds=5))
    reader.accept_info(dict(accid=reader.serial, data=dict(sw_version=CFG['firmware'], motor='OK',
        working_mode='developer_mode', working_mode_valid=True, collision_enable=True,
        collision_enable_valid=True, compliant_enable=False, compliant_enable_valid=True)))
    reader.commands = []
    reader.ws = ws = FakeSocket(reader)
    with patch.multiple(motion, monotonic=lambda: ws.now, sleep=ws.sleep):
        yield reader


class MotionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        robot = fake_robot()
        self.reader = robot.__enter__()
        self.addCleanup(robot.__exit__, None, None, None)
        self.ws = self.reader.ws
        self.commands = self.reader.commands
        self.cancel = asyncio.Event()
        self.job = motion.Motion(self.reader, CFG, self.cancel)

    async def test_side_lift_observe_and_one_smooth_move_per_transfer_stage(self):
        obs = await self.job.observe()
        self.assertEqual(obs, dict(tcp=START, peer_tcp=RIGHT, right_tcp=RIGHT, q=Q))
        self.assertEqual([m['data']['joint'] for m in self.commands[:2]], [motion.SIDE_Q, Q])
        self.assertGreater(self.ws.now, sum(m['data']['time'] for m in self.commands[:2]))
        await self.job.transfer(obs, STEPS)
        jaws = [m['data'] for m in self.commands if m['title'] == CLAW]
        self.assertEqual([m['left_opening'] for m in jaws], [94, 0, 94])
        self.assertTrue(all(set(m) == {'left_opening', 'left_speed', 'left_force'} for m in jaws))
        goals = [goal for _, goal in STEPS if not isinstance(goal, str)]
        durations = (math.hypot(.03, .02)/.04, .6, .44/.50, .44/.35, math.hypot(.05, .02)/.08)
        moves = [m['data'] for m in self.commands if m['title'] == MOVE]
        self.assertEqual(len(moves), len(goals))
        for move, goal, duration in zip(moves, goals, durations):
            pos = move['pos']
            self.assertEqual(pos[7:], [.42, -.26, .32, 0, 1, 0, 0])
            self.assertEqual([*pos[:3], *pos[4:7], pos[3]], goal)
            self.assertAlmostEqual(move['time'], duration)
        self.assertFalse(self.job.motion_blocked or self.job.holding_object_possible)
        self.assertIsNone(self.reader._pose_servo)
        self.assertFalse(self.reader._pose_feedback_leases)

    async def test_right_transfer_keeps_left_stationary_on_wire(self):
        self.ws.jaw_side = 'right'
        job = motion.Motion(self.reader, dict(CFG, arm='right'), self.cancel)
        obs = await job.observe()
        self.assertEqual(obs, dict(tcp=RIGHT, peer_tcp=START, left_tcp=START, q=Q))
        self.assertEqual([m['data']['joint'] for m in self.commands[:2]], [motion.SIDE_Q, Q])
        with self.assertRaises(ValueError):  # A late left-only destination fails before pickup.
            await job.transfer(obs, [*RIGHT_STEPS[:2], ('place', PICK), *RIGHT_STEPS[3:]])
        self.assertEqual(len(self.commands), 3)

        await job.transfer(obs, RIGHT_STEPS)
        jaws = [m['data'] for m in self.commands if m['title'] == CLAW]
        self.assertEqual(jaws, [dict(right_opening=v, right_speed=15, right_force=30) for v in (94, 0, 94)])
        moves = [m['data']['pos'] for m in self.commands if m['title'] == MOVE]
        self.assertEqual(len(moves), 3)
        for pos, step in zip(moves, (0, 2, 4)):
            self.assertEqual(pos[:7], [.42, .26, .32, 0, 1, 0, 0])
            self.assertEqual(pos[7:], [*RIGHT_STEPS[step][1][:3], 0, 1, 0, 0])
        self.assertFalse(job.motion_blocked or job.holding_object_possible)

    async def test_right_transfer_stops_on_peer_drift_or_descent_obstruction(self):
        for fault in ('left_joint', 'left_tcp', 'blocked'):
            with self.subTest(fault=fault), fake_robot() as r:
                r.ws.jaw_side = 'right'
                job = motion.Motion(r, dict(CFG, arm='right'), asyncio.Event())
                obs = await job.observe()
                r.commands.clear()

                def disturb(title, reply):
                    if title != MOVE:
                        return
                    if fault == 'left_joint':
                        r.ws.q = [Q[0]+math.radians(1.1), *Q[1:]]
                    else:
                        r.ws.pos = r.ws.pos.copy()
                        if fault == 'left_tcp':
                            r.ws.pos[0] += .016
                        else:
                            r.ws.pos[9] += .006

                r.ws.fault = disturb
                with self.assertRaises(ValueError):
                    await job.transfer(obs, RIGHT_STEPS)
                self.assertEqual([m['title'] for m in r.commands], [MOVE])
                self.assertAlmostEqual(r.commands[0]['data']['pos'][9], .31)
                self.assertTrue(job.motion_blocked)

    async def test_no_side_lift_when_already_at_observation(self):
        self.ws.q = Q
        await self.job.observe()
        self.assertEqual([m['title'] for m in self.commands], [CLAW])

    async def test_high_bent_arms_move_directly_to_observation(self):
        # Shanghai DACH_TRON2A_379: both hands clear the table despite the right arm angles.
        self.ws.q = [-.6981, 1.0472, -1.0472, -1.0472, .5236, -.5236, -.5236,
                     -.9, -.9, .95, -.95, .55, -.6, .7]
        await self.job.observe()
        self.assertEqual([c['data']['joint'] for c in self.commands if c['title'] == 'request_movej'], [Q])

    async def test_table_height_selects_lateral_lift_from_same_posture(self):
        start = motion.SIDE_Q.copy()
        start[3] = start[10] = -1.3
        for floor, route in [(-.66, [Q]), (-.40, [motion.SIDE_Q, Q])]:
            with self.subTest(floor=floor), fake_robot() as r:
                r.ws.q = start
                job = motion.Motion(r, dict(CFG, table_z_min_m=floor), asyncio.Event())
                await job.observe()
                self.assertEqual([c['data']['joint'] for c in r.commands if c['title'] == 'request_movej'], route)

    async def test_low_right_tcp_blocks_open_at_observation(self):
        self.ws.q = Q
        self.ws.pos[9] = CFG['table_z_min_m'] - .001
        with self.assertRaisesRegex(ValueError, 'safety floor'):
            await self.job.observe()
        self.assertFalse(self.commands or self.job.motion_sent)

    async def test_right_tcp_floor_overrides_drift_tolerance_during_move(self):
        self.ws.pos[9] = CFG['table_z_min_m'] + .001
        obs = await self.job.observe()
        self.commands.clear()

        def drift(title, reply):
            if title == POSE and self.commands:
                reply['data']['right_position'][2] -= .002  # Within the 3 mm pose tolerance.

        self.ws.fault = drift
        with self.assertRaisesRegex(ValueError, 'safety floor'):
            await self.job.transfer(obs, STEPS)
        self.assertEqual([m['title'] for m in self.commands], [MOVE])
        self.assertTrue(self.job.motion_blocked)

    async def test_pre_send_guard_and_pre_cancel_send_nothing(self):
        def changed():
            raise ValueError('expired')
        self.job.before_send = changed
        with self.assertRaisesRegex(ValueError, 'expired'):
            await self.job.observe()
        self.cancel.set()
        with self.assertRaises(asyncio.CancelledError):
            await self.job.observe()
        self.assertFalse(self.commands or self.job.motion_sent or self.job.motion_blocked)

    async def test_bad_status_or_owner_at_admission(self):
        for change in [dict(motor='FAULT'), dict(sw_version='new'), dict(compliant_enable=True),
                       dict(collision_enable=False), dict(working_mode_valid=1)]:
            with patch.dict(self.reader.info, change), self.assertRaises(ValueError):
                motion.Motion(self.reader, CFG, self.cancel)
        with self.reader.pose_servo({}), self.assertRaises(ValueError):
            motion.Motion(self.reader, CFG, self.cancel)
        self.reader.configuration['mode'] = 'wheel_foot'
        with self.assertRaises(ValueError):
            motion.Motion(self.reader, CFG, self.cancel)
        self.assertFalse(self.commands)

    async def test_frozen_feedback_never_counts_as_stable(self):
        for self.ws.freeze in ('joint', 'jaw'):
            with self.assertRaisesRegex(ValueError, 'timeout'):
                await self.job.observe()
        self.assertFalse(self.commands)

    async def test_drift_and_late_out_of_bounds_goal_refuse_entire_plan(self):
        obs = await self.job.observe()
        self.commands.clear()
        with self.assertRaises(ValueError):
            await self.job.transfer(obs, STEPS[:-1]+[('invalid', [.9, *START[1:]])])
        self.ws.pos[7] += .016
        with self.assertRaises(ValueError):
            await self.job.transfer(obs, STEPS)
        self.assertFalse(self.commands)

    async def test_observation_allows_peer_drift_but_not_camera_drift(self):
        obs = await self.job.observe()
        self.commands.clear()
        self.ws.pos[7] += .01
        await self.job.verify_observation(obs)
        self.ws.pos[0] += .004
        with self.assertRaises(ValueError):
            await self.job.verify_observation(obs)
        self.assertFalse(self.commands)

    async def test_no_move_after_ack_if_not_stationary_or_stale_mode(self):
        def fail(title, reply):
            if title == MOVE:
                self.reader.info['collision_enable'] = False
        obs = await self.job.observe()
        self.ws.fault = fail
        with self.assertRaises(ValueError):
            await self.job.transfer(obs, STEPS)
        self.assertEqual([m['title'] for m in self.commands[3:]], [MOVE])
        self.assertTrue(self.job.motion_blocked)

    async def test_cancel_unknown_ack_disconnect_or_no_progress_at_close_never_release(self):
        for fault in ('cancel', 'ack', 'disconnect', 'opening', 'session'):
            with self.subTest(fault=fault), fake_robot() as reader:
                job = motion.Motion(reader, CFG, asyncio.Event())
                obs = await job.observe()
                reader.commands.clear()

                def fail(title, reply):
                    if title == CLAW:
                        if fault == 'cancel':
                            job.cancelled.set()
                        elif fault == 'ack':
                            reply['guid'] = 'unrelated'
                        elif fault == 'disconnect':
                            reader.disconnect('synthetic')
                        elif fault == 'session':
                            reader.ws = FakeSocket(reader)
                reader.ws.fault = fail
                reader.ws.freeze = fault
                with self.assertRaises((ValueError, asyncio.CancelledError)):
                    await job.transfer(obs, STEPS)
                self.assertTrue(job.holding_object_possible and job.motion_blocked)
                self.assertEqual(reader.commands[-1]['data']['left_opening'], 0)
                self.assertEqual(sum(m['title'] == CLAW for m in reader.commands), 1)
                self.assertIsNone(reader._pose_servo)
                with self.assertRaises(ValueError):
                    await job.settle_cancel()
                with self.assertRaises(ValueError):
                    await job.observe()

    def test_side_lift_clearance_ends_at_workbench_edge(self):
        start = [0.0] * 14
        motion._check_path(start, motion.SIDE_Q, -.45, side_lift=True)
        with self.assertRaisesRegex(ValueError, 'floor'):
            motion._check_path(start, motion.SIDE_Q, -.45)
        with self.assertRaisesRegex(ValueError, 'floor'):
            motion._check_path(start, Q, -.45, side_lift=True)

    def test_movej_preflight_table_links_and_arm_spacing(self):
        home = list(map(math.radians, NOMINAL_HOME))
        floor = CFG['table_z_min_m']
        self.assertTrue(motion._low(Q, -.33))  # Too little clearance for a higher table.
        self.assertFalse(motion._low(Q, floor))
        motion._check_path(home, motion.SIDE_Q, floor, side_lift=True)
        motion._check_path(motion.SIDE_Q, Q, floor)
        with self.assertRaisesRegex(ValueError, 'floor'):
            motion._check_path(home, Q, floor, side_lift=True)  # Low reach beyond rear clearance.
        points = motion.Geometry().positions(Q)
        with patch.object(motion.Geometry, 'positions', return_value=points):
            # Both endpoints are outside the sphere, but the intervening link crosses it.
            points['elbow_L_Link'] = [-.2, 0, .37]
            points['wrist_yaw_L_Link'] = [.4, 0, .37]
            with self.assertRaisesRegex(ValueError, 'head clearance'):
                motion._check_path(Q, Q, floor)
            points['elbow_L_Link'] = points['elbow_R_Link']
            with self.assertRaisesRegex(ValueError, 'arm clearance'):
                motion._check_path(Q, Q, floor)

    async def test_long_move_allows_smooth_36_degrees_then_waits_for_stop(self):
        obs = await self.job.observe()
        self.commands.clear()
        guards = []
        self.job.before_send = lambda: guards.append(self.ws.now)

        async def advance(delay):
            if len(self.commands) == 1:
                elapsed = self.ws.now + delay - guards[0]
                self.ws.q = [Q[0] - math.radians(min(36, 20*elapsed)), *Q[1:]]
                self.ws.velocity = .2 if elapsed < 2.2 else 0  # Still moving after the 2 s command.
            await self.ws.sleep(delay)

        def lag(title, reply):
            if title == MOVE and len(self.commands) == 1:
                self.ws.pos = list(self.ws.pos)
                self.ws.pos[0] -= .004
            if title == POSE and self.commands:
                self.assertGreaterEqual(self.ws.now - guards[0], 2. - 1e-9)
                reply['data']['right_position'][0] += .010

        self.ws.fault = lag
        with patch.object(motion, 'sleep', advance):
            await self.job.transfer(obs, [('above_pick', [.58, *START[1:]]), *STEPS])
        self.assertAlmostEqual(self.commands[0]['data']['time'], 2.)
        self.assertGreaterEqual(guards[1] - guards[0], 2.2 + motion.STABILITY_SECONDS - 1e-9)
        self.assertEqual(len(guards), len(self.commands))
        self.assertFalse(self.job.motion_blocked)

    async def test_stall_stale_peer_and_joint_jump_block_next_stage(self):
        for fault in ('stall', 'stale', 'peer', 'joint', 'jump', 'final_jump'):
            with self.subTest(fault=fault), fake_robot() as r:
                job = motion.Motion(r, CFG, asyncio.Event())
                r.ws.q = Q
                obs = await job.observe()
                r.commands.clear()

                def fail(title, reply):
                    if not r.commands or title not in (MOVE, POSE):
                        return
                    if fault == 'joint':
                        # Two small changes exceed 1 degree relative to the original peer posture.
                        r.ws.q = Q.copy()
                        r.ws.q[7] += math.radians(.6 if title == MOVE else 1.1)
                    elif fault == 'final_jump':
                        # Both samples are near the start, but 30 degrees apart.
                        r.ws.q = [Q[0]+math.radians(20 if title == MOVE else -10), *Q[1:]]
                    elif title != MOVE:
                        return
                    elif fault == 'stall':
                        r.ws.pos = [*START[:3], *r.ws.pos[3:]]
                    elif fault == 'stale':
                        r.ws.freeze = 'joint'
                    elif fault == 'peer':
                        r.ws.pos[7] += .016
                    elif fault == 'jump':
                        r.ws.q = [Q[0]+math.radians(26), *Q[1:]]

                r.ws.fault = fail
                with self.assertRaises(ValueError) as caught:
                    await job.transfer(obs, STEPS)
                if fault in ('jump', 'final_jump'):
                    self.assertIn('joint jump', str(caught.exception))
                self.assertEqual([c['title'] for c in r.commands], [MOVE])
                self.assertTrue(job.motion_blocked)

    async def test_refine_endpoint_twice_only_within_bounded_residual(self):
        for offset, misses, count in [(.006, 2, 3), (.006, 3, 3), (.016, 1, 1)]:
            with self.subTest(offset=offset, misses=misses), fake_robot() as r:
                job = motion.Motion(r, CFG, asyncio.Event())
                r.ws.q = Q
                obs = await job.observe()
                r.commands.clear()

                def residual(title, reply):
                    if title == MOVE and len(r.commands) <= misses:
                        r.ws.pos = list(r.ws.pos)
                        r.ws.pos[0] = .43 - offset  # Fixed physical stop, independent of command.
                    # Once released, FakeSocket follows the command (including any overshoot).

                r.ws.fault = residual
                steps = [('descend', [.43, *START[1:]]), *STEPS[1:]]
                with self.assertRaises(ValueError) as error:
                    await job.transfer(obs, steps)
                self.assertEqual([m['title'] for m in r.commands], [MOVE]*count)
                self.assertTrue(job.motion_blocked)
                if offset == .006:
                    mm = 8 if misses == 2 else 6
                    self.assertIn(f'{mm:.2f} mm, 0.0000 rad', str(error.exception))
                    for c, x in zip(r.commands, (.43, .436, .438)):
                        self.assertAlmostEqual(c['data']['pos'][0], x)
                        self.assertGreaterEqual(c['data']['time'], .6)

    async def test_transfer_never_compensates_below_descent_goal(self):
        obs = await self.job.observe()
        self.commands.clear()
        goal = [.42, .26, .31, *START[3:]]

        def obstacle(title, reply):
            if title == MOVE:
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] = max(self.ws.pos[2], goal[2]+.006)

        self.ws.fault = obstacle
        with self.assertRaises(ValueError):
            await self.job.transfer(obs, [('descend', goal), *STEPS[1:]])
        self.assertTrue(self.job.motion_blocked)
        self.assertEqual([m['title'] for m in self.commands], [MOVE])
        self.assertAlmostEqual(self.commands[0]['data']['pos'][2], goal[2])

    async def test_descent_overshoot_below_floor_blocks_close_even_within_tolerance(self):
        obs = await self.job.observe()
        self.commands.clear()
        goal = [.47, .26, self.job.floor + .001, *START[3:]]

        def overshoot(title, reply):
            if title == MOVE and len(self.commands) == 1:
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] = self.job.floor - .001

        self.ws.fault = overshoot
        with self.assertRaisesRegex(ValueError, 'safety floor'):
            await self.job.transfer(obs, [('descend', goal), *STEPS[1:]])
        self.assertTrue(self.job.motion_blocked)
        self.assertEqual([m['title'] for m in self.commands], [MOVE])
        self.assertGreaterEqual(self.commands[0]['data']['pos'][2], goal[2])

    async def test_press_guard_refusal_vs_lost_ack(self):
        for arm, start, sent in [('left', START, False), ('left', START, True),
                                 ('right', RIGHT, False), ('right', RIGHT, True)]:
            with self.subTest(arm=arm, sent=sent), fake_robot() as r:
                steps = [('pre_contact', [*start[:2], .31, *start[3:]]),
                         ('press', [*start[:2], .30, *start[3:]]), ('hold', .1), ('retract', start)]
                r.ws.jaw_side = arm
                job = motion.Motion(r, dict(CFG, arm=arm), asyncio.Event())
                obs = await job.observe_closed()
                r.commands.clear()

                def guard():
                    if r.commands and not sent:
                        raise ValueError('expired before press')

                def lose_ack(title, reply):
                    if title == MOVE and len(r.commands) == 2:
                        raise asyncio.TimeoutError

                job.before_send = guard
                r.ws.fault = lose_ack
                with self.assertRaises(MoveError if sent else ValueError):
                    await job.press(obs, steps)
                self.assertEqual([m['title'] for m in r.commands], [MOVE]*(2 if sent else 1))
                z = 2 if arm == 'left' else 9
                self.assertAlmostEqual(r.commands[-1]['data']['pos'][z], .30 if sent else .31)
                self.assertIs(job.motion_blocked, sent)

    async def _endpoint(self, goal, right=RIGHT, **kwargs):
        await self.job.observe()
        self.commands.clear()
        self.job.peer_q = self.job.q[7:]
        with self.reader.pose_feedback(), self.reader.pose_servo({'motion_tool': 'vision_pick_and_drop'}) as token:
            self.job.token = token
            try:
                return await self.job._move(goal, right, **kwargs)
            finally:
                self.job.token = None

    async def test_move_duration_clamps_and_press_rotation_limit(self):
        tilted = [*START[:3], math.cos(.055), math.sin(.055), 0., 0.]  # 0.11 rad
        with self.assertRaisesRegex(ValueError, 'Press exceeds'):
            await self._endpoint(tilted, stage='press', pressing=True)
        self.assertFalse(self.commands)
        for stage, z, duration in [('return', -.08, 4.), ('retract', .16, 3.), ('press', .31, .8)]:
            with self.subTest(stage=stage):
                self.ws.pos[:3] = START[:3]
                await self._endpoint([*START[:2], z, *START[3:]], stage=stage, pressing=stage == 'press')
                self.assertEqual([m['data']['time'] for m in self.commands], [duration])

    async def test_stage_tolerances_accept_stable_residual_without_retry(self):
        for stage, xy, z, angle in [
                ('above_pick', .008, 0., .046), ('return', .010, 0., .05),
                ('pre_contact', .005, 0., .04), ('press', .010, -.006, .06), ('press', .010, .020, .06)]:
            with self.subTest(stage=stage):
                self.ws.pos[:7] = [*START[:3], 0., 1., 0., 0.]

                def residual(title, reply):
                    if title == MOVE:
                        self.ws.pos = self.ws.pos.copy()
                        self.ws.pos[0] += xy
                        self.ws.pos[2] += z
                        self.ws.pos[4:6] = [math.cos(angle / 2), math.sin(angle / 2)]

                self.ws.fault = residual
                goal = [.42, .26, .296 if stage == 'press' else .305, *START[3:]]
                await self._endpoint(goal, stage=stage, pressing=stage == 'press')
                self.assertEqual(len(self.commands), 1)
                self.assertFalse(self.job.motion_blocked)

    async def test_constant_droop_corrects_once_against_original_goal(self):
        def droop(title, reply):
            if title == MOVE:
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] -= .007

        self.ws.fault = droop
        goal = [.43, *START[1:]]
        bias = await self._endpoint(goal, stage='place')
        self.assertEqual(len(self.commands), 2)
        self.assertAlmostEqual(self.commands[-1]['data']['pos'][2], goal[2]+.007)
        self.assertAlmostEqual(bias[2], .007)
        self.assertAlmostEqual(math.dist(self.job.tcp[:3], goal[:3]), 0.)
        self.assertFalse(self.job.motion_blocked)
        self.assertEqual(await self.job._move(goal, RIGHT, bias=bias), (0., 0., 0.))
        self.assertEqual(len(self.commands), 2)

    async def test_bounded_endpoint_commands(self):
        for start, goal, initial, miss, limit in [
                ((.42, .26, .32), (.425, .26, .32), (.008, .008, 0.), None, .010),
                ((.72, .26, .32), (.731, .26, .32), None, (.011, 0., 0.), .001),
                ((.42, .26, -.45), (.42, .26, -.459), None, (0., 0., -.011), .001)]:
            with self.subTest(goal=goal):
                self.ws.pos[:3] = start

                def residual(title, reply):
                    if title == MOVE:
                        delta = miss if miss and len(self.commands) == 1 else (0., 0., 0.)
                        self.ws.pos = [*(x-d for x, d in zip(goal, delta)), *self.ws.pos[3:]]

                self.ws.fault = residual
                bias = await self._endpoint([*goal, *START[3:]], bias=initial)
                self.assertEqual(len(self.commands), 1 if initial else 2)
                sent = self.commands[-1]['data']['pos'][:3]
                self.assertAlmostEqual(math.dist(sent, goal), limit)
                self.assertLessEqual(sent[0], .732)
                self.assertGreaterEqual(sent[2], self.job.floor)
                for x, g, b in zip(sent, goal, bias):
                    self.assertAlmostEqual(x-g, b)
                    self.assertLessEqual(abs(b), .008 + 1e-12)

    async def test_press_drops_z_bias_and_never_retries(self):
        def early_stop(title, reply):
            if title == MOVE:
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] += .016  # Above the measured start of a 14 mm press.

        self.ws.fault = early_stop
        with self.assertRaisesRegex(ValueError, 'timeout'):
            await self._endpoint([.42, .26, .306, *START[3:]], pressing=True, bias=(0., 0., .007))
        self.assertEqual(len(self.commands), 1)
        self.assertAlmostEqual(self.commands[0]['data']['pos'][2], .306)
        self.assertTrue(self.job.motion_blocked)

    async def test_bias_cannot_approach_right_tcp(self):
        right = [.42, .07, .32, *RIGHT[3:]]
        self.ws.pos[7:10] = right[:3]
        with self.assertRaises(ValueError):
            await self._endpoint([.42, .251, .32, *START[3:]], right, bias=(0., -.005, 0.))
        self.assertEqual(self.commands, [])

    async def test_clear_command_endpoints_can_have_an_unsafe_segment(self):
        right = [.52, .10, .32, *RIGHT[3:]]
        goal = [.62, .26, .32, *START[3:]]
        for endpoint in (START, goal):
            self.assertGreater(math.dist(endpoint[:3], right[:3]), .18)
        self.ws.pos[7:10] = right[:3]
        with self.assertRaisesRegex(ValueError, 'Unsafe MoveP'):
            await self._endpoint(goal, right)
        self.assertEqual(self.commands, [])

    async def test_return_checks_joint_target_not_old_tcp_repeatability(self):
        obs = await self.job.observe()
        self.commands.clear()

        def drift(title, reply):
            if title == MOVE:
                self.ws.q = [Q[0]+.04, *Q[1:]]
            elif title == 'request_movej':
                self.ws.pos[0] += .006

        self.ws.fault = drift
        await self.job.transfer(obs, STEPS)
        self.assertEqual(self.commands[-1]['data']['joint'], Q)
        self.assertFalse(self.job.motion_blocked)

    async def test_cancel_after_ack_waits_duration_and_verifies_without_writes(self):
        for unknown in (False, True):
            with self.subTest(unknown=unknown), fake_robot() as r:
                job = motion.Motion(r, CFG, asyncio.Event())

                def cancel(title, reply):
                    if title == 'request_movej':
                        job.cancelled.set()
                        if unknown:
                            reply['guid'] = 'unknown'

                r.ws.fault = cancel
                with self.assertRaises(MoveError if unknown else asyncio.CancelledError):
                    await job.observe()
                self.assertTrue(job.motion_blocked)
                if unknown:
                    with self.assertRaises(ValueError):
                        await job.settle_cancel()
                    self.assertTrue(job.motion_blocked)
                else:
                    await job.settle_cancel()
                    self.assertGreater(r.ws.now, r.commands[0]['data']['time'] + .5)
                    self.assertFalse(job.motion_blocked)
                self.assertEqual(len(r.commands), 1)

    async def test_verify_stopped_read_only_not_an_open_or_unlock_command(self):
        self.ws.opening = 8
        self.job.motion_blocked = True
        await self.job.verify_stopped()
        self.assertTrue(self.job.motion_blocked)
        self.ws.velocity = .08
        with self.assertRaisesRegex(ValueError, 'timeout'):
            await self.job.verify_stopped()
        self.assertFalse(self.commands)

    async def test_movep_requires_owner_valid_pose_and_matching_reply(self):
        with self.assertRaises(MoveError):
            await self.reader.send_move_p(START, RIGHT, .2, None)
        for bad in (True, float('nan'), .99):
            with self.assertRaises(ValueError):
                await self.reader.send_move_p([bad, *START[1:]], RIGHT, .2, None)
        self.assertFalse(self.commands)
        for change in [dict(accid='OTHER'), dict(title='response_movej'), dict(guid='old'),
                       dict(data={'result': 'unknown'})]:
            self.ws.fault = lambda title, reply: reply.update(change)
            with self.reader.pose_servo({}) as token, self.assertRaises(MoveError):
                await self.reader.send_move_p(START, RIGHT, .2, token)
            self.assertFalse(self.reader.movep_pending)
        self.ws.fault = None
        self.ws.pos[3:7] = [0]*4
        with self.assertRaises(ValueError):
            await self.reader.read_move_pose()
