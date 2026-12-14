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
           open_mm=85, close_mm=0, speed=15, force=30, table_z_min_m=-.1)
START = [.42, .26, .32, 1., 0., 0., 0.]
RIGHT = [.42, -.26, .32, 1., 0., 0., 0.]
PICK = [.45, .26, .30, *START[3:]]
STEPS = [('down', PICK), ('close', 'close'), ('up', [.45, .26, .32, *START[3:]]),
         ('turn', [.45, .26, .32, math.cos(.11), math.sin(.11), 0., 0.]),
         ('place', [.47, .26, .30, *START[3:]]), ('open', 'open'), ('back', START)]


class FakeSocket:
    closed = False
    now = 0.
    stamp = 0
    opening = 0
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
        r.joints = joint_state(dict(result='success', q=self.q+[0, 0], dq=[0]*16,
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
            result.update(timestamp=1 if self.freeze == 'jaw' else self.stamp,
                          left_speed=0, left_force=0, left_opening=self.opening)
        else:
            self.reader.commands.append(msg)
            if title == 'request_movej':
                self.q = data['joint']
            elif title == MOVE:
                self.pos = data['pos']
            elif title == CLAW:
                if self.freeze != 'opening':
                    self.opening = max(8, data['left_opening'])  # Contact short of closed.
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

    async def test_side_lift_observe_transfer_hold_peer_and_segment_limits(self):
        obs = await self.job.observe()
        self.assertEqual(obs, dict(tcp=START, right_tcp=RIGHT, q=Q))
        self.assertEqual([m['data']['joint'] for m in self.commands[:2]], [motion.SIDE_Q, Q])
        self.assertGreater(self.ws.now, sum(m['data']['time'] for m in self.commands[:2]))
        await self.job.transfer(obs, STEPS)
        jaws = [m['data'] for m in self.commands if m['title'] == CLAW]
        self.assertEqual([m['left_opening'] for m in jaws], [94, 0, 94])
        self.assertTrue(all(set(m) == {'left_opening', 'left_speed', 'left_force'} for m in jaws))
        previous = START
        moves = [m['data'] for m in self.commands if m['title'] == MOVE]
        self.assertGreater(len(moves), 6)
        for move in moves:
            pos = move['pos']
            self.assertEqual(pos[7:], [.42, -.26, .32, 0, 1, 0, 0])
            tcp = [*pos[:3], *pos[4:7], pos[3]]
            self.assertLessEqual(math.dist(previous[:3], tcp[:3]), .1*move['time'] + 1e-9)
            self.assertLessEqual(motion._angle(previous, tcp), .5*move['time'] + 1e-9)
            previous = tcp
        self.assertTrue(motion._near(previous, START))
        self.assertFalse(self.job.motion_blocked or self.job.holding_object_possible)
        self.assertIsNone(self.reader._pose_servo)
        self.assertFalse(self.reader._pose_feedback_leases)

    async def test_no_side_lift_when_already_at_observation(self):
        self.ws.q = Q
        await self.job.observe()
        self.assertEqual([m['title'] for m in self.commands], [CLAW])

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
        self.assertTrue(self.job.motion_blocked and self.job.recovery_required)

    async def test_pre_send_guard_and_pre_cancel_send_nothing(self):
        def changed():
            raise ValueError('expired')
        self.job.before_send = changed
        with self.assertRaisesRegex(ValueError, 'expired'):
            await self.job.observe()
        self.cancel.set()
        with self.assertRaises(asyncio.CancelledError):
            await self.job.observe()
        self.assertFalse(self.commands or self.job.motion_sent or self.job.recovery_required)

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
        self.ws.pos[7] += .01
        with self.assertRaises(ValueError):
            await self.job.transfer(obs, STEPS)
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
                self.assertTrue(job.holding_object_possible and job.motion_blocked and job.recovery_required)
                self.assertEqual(reader.commands[-1]['data']['left_opening'], 0)
                self.assertEqual(sum(m['title'] == CLAW for m in reader.commands), 1)
                self.assertIsNone(reader._pose_servo)
                with self.assertRaises(ValueError):
                    await job.observe()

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
