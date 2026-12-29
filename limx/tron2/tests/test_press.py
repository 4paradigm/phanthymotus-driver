"""Offline press: real geometry, inputs, Adapter and motion; no ROS or sockets."""
import asyncio
import io
import json
import math
import os
import ssl
import time
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

from device import Adapter
from pick_place import inputs as ip, motion
from pick_place.geometry import load_config, plan_press, validate_press_args
from reset import HomeFileMissingError
from ros2 import JsonPublisher
from test_pick_geometry import bridge_meta, observation, profile
from test_pick_inputs import FakeBus, image, jpeg, Z
from test_pick_motion import CLAW, MOVE, Q, fake_robot
from test_sensors import settings

PRESS, PICK = 'press', 'vision_pick_and_drop'
POINT = dict(point_x=0., point_y=0.)
OBSERVE = dict(action='observe', confirm_motion=True)
REQUEST = dict(action='press', confirm_motion=True, **POINT)
TOPICS = [t['topic'] for t in ip.TOPIC_IN_RGBD]


def config(data):
    path = MagicMock()
    path.return_value.open.side_effect = lambda *a: io.BytesIO(json.dumps(data).encode())
    return patch('pick_place.geometry.Path', path)


class PressGeometry(unittest.TestCase):
    def test_profile_compatibility(self):
        cfg = profile()
        with fake_robot() as reader:
            with config(cfg):
                loaded = load_config(reader)
                self.assertEqual(loaded['press_offset_m'], cfg['grasp_offset_m'])
                self.assertEqual(loaded['press_close_mm'], 0.)
            with config(dict(cfg, press_close_mm=8)):
                self.assertEqual(load_config(reader)['press_close_mm'], 8)
            for changes in (dict(press_offset_m=-.081), dict(press_offset_m=.201),
                            dict(press_close_mm=-.1), dict(press_close_mm=True),
                            dict(press_close_mm=cfg['open_mm']-2), dict(press_force=1)):
                with self.subTest(changes=changes), config(dict(cfg, **changes)), self.assertRaises(ValueError):
                    load_config(reader)

    def test_overrides_cannot_supply_hardware_or_bypass_profile_checks(self):
        cfg = profile()
        with fake_robot() as reader, config(cfg):
            for key in ('arm', 'accid', 'firmware', 'camera_serial', 'rgb_intrinsics', 'depth_intrinsics',
                        'depth_to_color', 'T_tcp_from_color', 'depth_scale_m', 'accepted_for_robot_motion'):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    load_config(reader, overrides={key: cfg[key]})
            for override in (dict(speed=True), dict(table_z_min_m=-.04), dict(press_close_mm=63)):
                with self.assertRaises(ValueError):
                    load_config(reader, overrides=override)
            cfg['accepted_for_robot_motion'] = False
            with self.assertRaises(ValueError):
                load_config(reader, overrides=dict(force=10))

    def test_arguments(self):
        limits = dict(point_x=(-1, 1), point_y=(-1, 1), press_depth_mm=(1, 10),
                      hold_s=(.1, 3), approach_m=(.03, .12))
        for key, (lo, hi) in limits.items():
            for bound in (lo, hi):
                validate_press_args({**POINT, key: bound})
            for bad in (lo-.01, hi+.01, True, float('nan')):
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    validate_press_args({**POINT, key: bad})
        for args in ({'point_x': 0}, {'point_y': 0}, dict(POINT, observation_id='x'*129)):
            with self.assertRaises(ValueError):
                validate_press_args(args)

    def test_nominal_table_tolerance_does_not_lower_tcp_floor(self):
        cfg, obs = dict(profile(), press_offset_m=.025), observation()
        args = dict(POINT, press_depth_mm=6)
        for height in (.0079, .005, 0., -.004, .25):
            obs['aligned_depth'].fill(.35 - height)
            target_z = dict(plan_press(args, obs, cfg))['press'][2]
            self.assertAlmostEqual(target_z, cfg['table_z_m'] + height + .025 - .006)
        with self.assertRaisesRegex(ValueError, 'table clearance'):
            obs['aligned_depth'].fill(.354)
            plan_press(args, obs, dict(cfg, press_offset_m=.019))
        obs['aligned_depth'].fill(.3541)  # TCP is safe, but the tip would exceed the 10 mm allowance.
        with self.assertRaisesRegex(ValueError, '^Press depth reaches calibrated table surface$'):
            plan_press(args, obs, cfg)

    def test_five_mm_target_and_overhang(self):
        cfg, obs = dict(profile(), press_offset_m=.02), observation()
        obs['aligned_depth'].fill(.345)
        steps = plan_press(dict(POINT, point_x=.25), obs, cfg)
        path = dict(steps)
        self.assertEqual(list(path), ['above_button', 'approach', 'pre_contact', 'press', 'hold',
                                      'retract', 'return_raise', 'return'])
        self.assertEqual(path['hold'], .5)
        for stage, z in [('approach', .045), ('pre_contact', .003), ('press', -.009), ('retract', .045)]:
            self.assertAlmostEqual(path[stage][2], z)
        self.assertEqual(path['return'], obs['tcp'])
        self.assertEqual(path['above_button'][2], path['return_raise'][2])
        self.assertAlmostEqual(path['above_button'][0], .42+.345*80/500)
        self.assertLessEqual(max(p[2] for k, p in steps if k != 'hold'), obs['tcp'][2])
        obs['aligned_depth'].fill(.06)
        low = dict(plan_press(POINT, obs, dict(cfg, table_z_m=.25, table_z_min_m=.26)))
        self.assertAlmostEqual(low['raise'][2], .33)
        self.assertEqual(low['above_observation'][2], low['raise'][2])
        shallow = dict(POINT, press_depth_mm=1)
        obs['aligned_depth'].fill(.347)
        plan_press(shallow, obs, cfg)
        for invalid in (.361, .099, 0.):
            obs['aligned_depth'].fill(invalid)
            with self.assertRaises(ValueError):
                plan_press(shallow, obs, cfg)
        obs['aligned_depth'].fill(.345)
        with self.assertRaises(ValueError):
            plan_press(POINT, obs, dict(cfg, press_offset_m=.008))
        obs['right_tcp'][:3] = [.42, .13, .182]  # Between otherwise clear endpoints.
        with self.assertRaises(ValueError):
            plan_press(POINT, obs, cfg)


class Bus(FakeBus):
    """Keep subscriptions distinct when both tools use the same cameras."""
    def subscribe_image(self, topic, callback):
        handle = (topic, callback)
        self.callbacks[handle] = callback
        return handle

    subscribe_json = subscribe_image

    def feed(self, stamp, depth=Z, skew=0.):
        for topic, cb in self.callbacks:
            if topic == ip.RGB:
                cb(image(stamp, jpeg((640, 480))))
            elif topic == ip.DEPTH:
                cb(image(stamp-skew, depth, True))
            else:
                cb(json.dumps(dict(timestamp=stamp, count=0, objects=[])))


class PressInputs(unittest.IsolatedAsyncioTestCase):
    async def test_no_vop_and_independent_stop(self):
        bus = Bus()
        press = ip.ObservationInputs(bus, require_objects=False)
        pick = ip.ObservationInputs(bus)
        press.start(dict(input_topics=TOPICS))
        self.assertEqual({t for t, cb in bus.callbacks}, {ip.DEPTH, ip.RGB})
        after = time.time()
        await asyncio.sleep(.001)
        bus.feed(time.time())
        frame = await asyncio.wait_for(press.snapshot(after, asyncio.Event()), 1)
        self.assertEqual(frame['synchronization']['timestamp_source'], 'rgb_relay/depth_relay')
        self.assertNotIn('objects', frame)
        with patch.object(ip, 'SYNC_TIMEOUT', .02), self.assertRaisesRegex(RuntimeError, 'Timed out'):
            await press.snapshot(time.time(), asyncio.Event())
        for first, second in ((press, pick), (pick, press)):
            pick.start(dict(input_topics=list(ip.TOPICS)))
            self.assertEqual(len(bus.callbacks), 5)
            first.stop()
            bus.feed(time.time())
            second.require_ready(profile())
            second.stop()
            press.start(dict(input_topics=TOPICS))
        after = time.time()
        with patch.object(ip.time, 'time', return_value=after + 1):
            bus.feed(after + .7, skew=.6)
            press.require_ready(profile())
            with patch.object(ip, 'SYNC_TIMEOUT', .02), self.assertRaisesRegex(RuntimeError, 'Timed out'):
                await press.snapshot(after, asyncio.Event())
            bus.feed(after + .9, skew=.3)
            press.require_ready(profile())
            frame = await press.snapshot(after, asyncio.Event())
            self.assertEqual(frame['synchronization']['rgb_depth_skew_ms'], 300)
            bus.feed(after - 4)
            with self.assertRaises(ValueError):
                press.require_ready(profile())
        press.stop()

    def test_only_two_local_sources(self):
        bus = JsonPublisher.__new__(JsonPublisher)
        bus.image_topics, bus.node = set(TOPICS), MagicMock()
        rows = {t: [SimpleNamespace(node_name=bus.node.get_name(), node_namespace=bus.node.get_namespace(),
                                    endpoint_gid=[i])] for i, t in enumerate(TOPICS, 1)}
        bus.node.get_publishers_info_by_topic.side_effect = rows.__getitem__
        self.assertTrue(bus.observation_sources(ip.RGB, ip.DEPTH))
        rows[ip.DEPTH][0].node_name = "foreign"
        self.assertIsNone(bus.observation_sources(ip.RGB, ip.DEPTH))
        bus.node.get_subscriptions_info_by_topic.assert_not_called()


class RightPressMotion(unittest.IsolatedAsyncioTestCase):
    async def test_right_press_corrects_pre_contact_but_caps_press_xy(self):
        cfg = dict(profile(), arm='right', table_z_m=-.47, table_z_min_m=-.46,
                   press_offset_m=.02, press_close_mm=10)
        with fake_robot() as r:
            r.ws.jaw_side, r.ws.opening = 'right', 60
            r.ws.pos[2] = r.ws.pos[9] = -.12
            job = motion.Motion(r, cfg, asyncio.Event())
            obs = await job.observe_closed()
            depth = observation()['aligned_depth']
            depth.fill(.345)
            obs.update(aligned_depth=depth, rgb_size=(640, 480))
            steps = plan_press(POINT, obs, cfg)
            contact = []

            def sag(title, reply):
                if title != MOVE:
                    return
                if (not contact and abs(r.ws.pos[9] + .437) < 1e-8) or 0 < len(contact) < 3:
                    contact.append(r.ws.pos[7:10])
                    r.ws.pos = r.ws.pos.copy()
                    r.ws.pos[8] -= .007
                    r.ws.pos[9] -= .0035

            r.ws.fault = sag
            await job.press(obs, steps)
            jaws = [m['data'] for m in r.commands if m['title'] == CLAW]
            self.assertEqual(jaws, [dict(right_opening=round(10*94/85, 6), right_speed=10, right_force=15)])
            moves = [m['data']['pos'] for m in r.commands if m['title'] == MOVE]
            self.assertTrue(all(p[:7] == [.42, .26, -.12, 0, 1, 0, 0] for p in moves))
            self.assertEqual(sum(p[9] < -.448 for p in moves), 1)
            self.assertEqual(len(contact), 3)
            for xyz, expected in zip(contact, ([.42, -.26, -.437], [.42, -.253, -.4335], [.42, -.255, -.449])):
                self.assertAlmostEqual(math.dist(xyz, expected), 0.)
            self.assertAlmostEqual(math.dist(moves[-1][7:10], obs['tcp'][:3]), 0.)
            self.assertFalse(job.motion_blocked)


class PressDriver(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        robot = fake_robot()
        self.reader = robot.__enter__()
        self.addCleanup(robot.__exit__, None, None, None)
        self.ws = self.reader.ws
        self.ws.pos[2] = self.ws.pos[9] = -.12
        cfg = dict(profile(), table_z_m=-.47, table_z_min_m=-.46, press_offset_m=.02)
        for ctx in (patch.dict(os.environ, AGENT_CORE_URL='https://core.invalid'), config(cfg)):
            ctx.start()
            self.addCleanup(ctx.stop)
        session = MagicMock(closed=False)
        self.post = session.post
        self.reply = self.post.return_value.__aenter__.return_value
        self.reply.status = 200
        self.reply.json = AsyncMock(side_effect=lambda: dict(ok=True, action_id=self.post.call_args.kwargs['json']['action_id']))
        cards = [PRESS, PICK, 'joints', 'camera_left', 'camera_left_depth', 'arm_control', 'move_head', 'gripper', 'loco_leg']
        a = self.a = Adapter(lambda *a: None, settings(enabled_cards=cards), self.reader, session)
        a.core_ssl = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        a.publisher = Bus()
        depth = a.depth_cameras['camera_left_depth']
        depth.meta = bridge_meta(cfg)
        self.addAsyncCleanup(a.press.close)
        self.addAsyncCleanup(a.pick_place.close)
        await a.execute_tool(PRESS, dict(action='start', input_topics=TOPICS))
        data = zlib.compress(b'\x59\x01' * (640 * 480))  # 345 mm: 5 mm above table

        def feed():
            for camera in (a.cameras['camera_left'], depth):
                camera.active, camera.last_frame_at = True, time.monotonic()
            a.publisher.feed(time.time(), data)
            self.timer = asyncio.get_running_loop().call_later(.04, feed)

        feed()
        self.addCleanup(lambda: self.timer.cancel())

    async def run_job(self, args, status='completed', name=PRESS):
        count = self.post.call_count
        accepted = await self.a.execute_tool(name, args)
        self.assertEqual(accepted['state'], 'running', accepted)
        owner = self.a.press if name == PRESS else self.a.pick_place
        await asyncio.wait_for(owner.task, 8)
        self.assertEqual(self.post.call_count, count + 1)
        acp = self.post.call_args.kwargs['json']
        self.assertEqual((acp['tool'], acp['action_id'], acp['status']),
                         (name, accepted['action_id'], status), acp)
        return acp['result']

    async def test_instance_overrides_reach_press_and_reset_to_host(self):
        call = self.a.execute_tool
        update = dict(action='config', press_offset_m=.024, press_close_mm=10, speed=21, force=19)
        applied = await call(PRESS, update)
        self.assertEqual((applied['state'], applied['motion_sent']), ('ready', False))
        info = await call(PRESS, {'action': 'info'})
        self.assertEqual(info['config_overrides'], applied['config'])
        self.assertEqual(info['config']['press_offset_m'], .024)
        self.assertEqual(set(info['config']), set(self.a.press.config_fields))
        pick = await call(PICK, {'action': 'info'})
        self.assertEqual(pick['config_overrides'], {})
        self.assertEqual(pick['config']['speed'], profile()['speed'])
        self.assertNotIn('press_offset_m', pick['config'])
        for bad in (dict(press_close_mm=63), dict(press_offset_m=.21), dict(approach_m=.04), dict(open_mm=85)):
            result = await call(PRESS, dict(action='config', speed=99, **bad))
            self.assertEqual(result['code'], 'INVALID_CONFIG')
        self.assertFalse(self.reader.commands)

        await self.run_job(OBSERVE)
        self.assertEqual([m['data'] for m in self.reader.commands if m['title'] == CLAW],
                         [dict(left_opening=round(10*94/85, 6), left_speed=21, left_force=19)])
        await call(PRESS, update)  # Replaying identical settings preserves the photo.
        self.assertTrue((await self.run_job(REQUEST))['press_motion_completed'])
        z = [m['data']['pos'][2] for m in self.reader.commands if m['title'] == MOVE]
        self.assertAlmostEqual(min(z), -.465 + .024 - .004)
        await self.run_job(OBSERVE)
        await call(PRESS, dict(action='config', press_offset_m='', press_close_mm=None))
        self.assertEqual((await call(PRESS, REQUEST))['code'], 'OBSERVATION_REQUIRED')
        info = await call(PRESS, {'action': 'info'})
        self.assertEqual(info['config_overrides'], dict(speed=21, force=19))
        self.assertEqual(info['config']['press_offset_m'], .02)
        self.assertEqual(info['config']['press_close_mm'], 0.)

    async def test_skewed_observe_and_camera_jitter_after_press_admission(self):
        self.timer.cancel()
        card = self.a.press
        snapshot = card.inputs.snapshot

        async def staggered(after, cancel):
            await asyncio.sleep(.31)  # Both frame stamps must be after the actual stop.
            self.a.publisher.feed(time.time(), skew=.30)
            return await snapshot(after, cancel)

        with patch.object(card.inputs, 'snapshot', staggered):
            seen = await self.run_job(OBSERVE)
        self.assertEqual(seen['synchronization']['rgb_depth_skew_ms'], 300)
        ack = await self.a.execute_tool(PRESS, REQUEST)
        self.assertEqual(ack['state'], 'running')
        card.inputs._reset()  # The accepted press uses the consumed observation.
        self.a.depth_cameras['camera_left_depth'].last_frame_at = None
        await asyncio.wait_for(card.task, 8)
        acp = self.post.call_args.kwargs['json']
        self.assertEqual((acp['action_id'], acp['status']), (ack['action_id'], 'completed'))

    async def test_observe_then_one_press_with_z_compliance(self):
        tool = next(t for t in self.a.tools() if t['name'] == PRESS)
        self.assertEqual(tool['topic_in'], ip.TOPIC_IN_RGBD)
        schema = tool['inputSchema']
        self.assertTrue(schema['x-is-dangerous'])
        self.assertEqual(schema['x-completion']['actions'], ['observe', 'press'])
        self.assertEqual((await self.a.execute_tool(PRESS, dict(OBSERVE, confirm_motion=1)))['state'], 'error')
        seen = await self.run_job(OBSERVE)
        self.assertFalse({'objects', 'count', 'image', '_mcp_images'} & seen.keys())
        args = dict(REQUEST, observation_id=seen['observation_id'], press_depth_mm=6)
        hits = []

        def contact(title, reply):
            if title == MOVE and self.ws.pos[2] < -.448:
                hits.append(self.ws.pos[2])
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] += .008

        self.ws.fault = contact
        result = await self.run_job(args)
        self.assertEqual(len(hits), 1)
        self.assertAlmostEqual(hits[0], -.451)
        moves = [m['data'] for m in self.reader.commands if m['title'] == MOVE]
        # Approach, pre-contact, one 14 mm stroke, retract from measured contact (+8 mm), return.
        expected = [(-.395, .275/.08), (-.437, .042/.04), (-.451, .014/.015),
                    (-.395, .048/.04), (-.12, .275/.08)]
        self.assertEqual(len(moves), len(expected))
        for move, (z, duration) in zip(moves, expected):
            self.assertAlmostEqual(move['pos'][2], z)
            self.assertAlmostEqual(move['time'], duration, places=5)
        self.assertTrue(result['press_motion_completed'] and result['return_completed'])
        self.assertIs(result['press_verified'], False)
        self.assertNotIn(CLAW, [m['title'] for m in self.reader.commands])
        self.assertAlmostEqual(self.ws.pos[2], -.12)
        again = await self.a.execute_tool(PRESS, args)
        self.assertEqual(again['code'], 'OBSERVATION_REQUIRED')
        self.assertEqual(self.post.call_count, 2)

    async def test_expired_or_drifted_observation_cannot_press(self):
        await self.run_job(OBSERVE)
        commands = len(self.reader.commands)
        wrong = await self.a.execute_tool(PRESS, dict(REQUEST, observation_id='other'))
        self.assertEqual(wrong['code'], 'OBSERVATION_MISMATCH')
        self.a.press.observation['expires'] = time.monotonic() - 1
        self.assertEqual((await self.a.execute_tool(PRESS, REQUEST))['code'], 'OBSERVATION_REQUIRED')
        self.assertEqual(len(self.reader.commands), commands)
        await self.run_job(OBSERVE)
        self.ws.opening = 10
        result = await self.run_job(REQUEST, 'error')
        self.assertFalse(result['motion_sent'])
        self.assertNotIn(MOVE, [m['title'] for m in self.reader.commands])

    async def test_open_closes_but_obstruction_fails(self):
        self.ws.opening = 60
        result = await self.run_job(OBSERVE, 'error')  # FakeSocket stops at raw 8, not zero
        self.assertTrue(result['motion_blocked'])
        self.assertFalse(result['holding_object_possible'])
        self.assertEqual([m['data']['left_opening'] for m in self.reader.commands if m['title'] == CLAW], [0])

    async def test_press_inherits_only_pre_contact_xy_bias(self):
        await self.run_job(OBSERVE)
        contact = []

        def sag(title, reply):
            if title != MOVE:
                return
            xyz = self.ws.pos[:3]
            # Inject constant tracking error at pre-contact, its correction and the press.
            if (not contact and abs(xyz[2] + .437) < 1e-8) or 0 < len(contact) < 3:
                contact.append(xyz)
                self.ws.pos = self.ws.pos.copy()  # Preserve the submitted command.
                for i, error in enumerate((.005, .004, .0035)):
                    self.ws.pos[i] -= error

        self.ws.fault = sag
        result = await self.run_job(REQUEST)
        self.assertTrue(result['press_motion_completed'] and result['return_completed'])
        # The combined 5/4 mm error is capped to 5 mm only during the press.
        self.assertEqual(len(contact), 3)
        scale = .005 / math.hypot(.005, .004)
        expected = ([.42, .26, -.437], [.425, .264, -.4335],
                    [.42 + .005*scale, .26 + .004*scale, -.449])
        for actual, goal in zip(contact, expected):
            for value, target in zip(actual, goal):
                self.assertAlmostEqual(value, target)
        moves = [m['data']['pos'][:3] for m in self.reader.commands if m['title'] == MOVE]
        self.assertEqual(sum(z < -.448 for _, _, z in moves), 1)
        retract = moves[moves.index(contact[-1]) + 1:]
        # Retract directly to the unbiased approach, then return to the observation height.
        self.assertEqual(len(retract), 2)
        self.assertAlmostEqual(math.dist(retract[0], [.42, .26, -.395]), 0.)
        self.assertAlmostEqual(math.dist(retract[1], [.42, .26, -.12]), 0.)

    async def test_pre_contact_obstruction_never_commands_below_target(self):
        await self.run_job(OBSERVE)
        moves = []

        def blocked(title, reply):
            if title == MOVE:
                moves.append(self.ws.pos[2])
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[2] = max(self.ws.pos[2], -.431)  # Stop 6 mm above pre-contact.

        self.ws.fault = blocked
        await self.run_job(REQUEST, 'error')
        self.assertAlmostEqual(min(moves), -.437)
        self.assertEqual(sum(abs(z + .437) < 1e-8 for z in moves), 1)

    async def test_long_press_sent_once_at_limited_speed(self):
        await self.run_job(OBSERVE)
        self.a.press.observation['aligned_depth'].fill(.338)  # 12 mm above table

        def lag(title, reply):
            if title == MOVE and self.ws.pos[2] <= -.429:
                self.ws.pos = self.ws.pos.copy()
                self.ws.pos[0] -= .005
                if self.ws.pos[2] > -.440:
                    self.ws.pos[2] += .0025  # Accepted pre-contact, 20.5 mm Z travel.

        self.ws.fault = lag
        result = await self.run_job(dict(REQUEST, press_depth_mm=10))
        self.assertTrue(result['press_motion_completed'] and result['return_completed'])
        strokes = [m['data'] for m in self.reader.commands
                   if m['title'] == MOVE and m['data']['pos'][2] < -.431]
        self.assertEqual(len(strokes), 1)
        stroke = strokes[0]
        self.assertAlmostEqual(stroke['pos'][0], .425)
        self.assertAlmostEqual(stroke['pos'][2], -.448)
        self.assertAlmostEqual(stroke['time'], math.hypot(.0205, .005) / .015)
        self.assertTrue(.8 <= stroke['time'] <= 2.)

    async def test_excessive_stroke_rejected_before_send_without_lock(self):
        await self.run_job(OBSERVE)

        def extended(*args):
            steps = plan_press(*args)
            dict(steps)['pre_contact'][2] = -.423  # 26 mm to the nominal press.
            return steps

        with patch('pick_place.press.plan_press', side_effect=extended):
            result = await self.run_job(REQUEST, 'error')
        moves = [m['data']['pos'][2] for m in self.reader.commands if m['title'] == MOVE]
        self.assertAlmostEqual(min(moves), -.423)
        self.assertFalse(result['motion_blocked'] or result['recovery_required'])
        self.assertIsNone(self.a.press.active)

    async def test_press_caps_pre_contact_bias_and_checks_unbiased_goal(self):
        await self.run_job(OBSERVE)
        contact = []

        def lag(title, reply):
            if title == MOVE and self.ws.pos[2] < -.436:
                contact.append(self.ws.pos[:3])
                self.ws.pos = self.ws.pos.copy()
                if self.ws.pos[2] > -.440:  # 8 mm lag reverses by 6 mm at contact.
                    self.ws.pos[0] -= .008
                else:
                    self.ws.pos[0] += .006  # 11 mm from nominal, only 6 mm from the biased command.

        self.ws.fault = lag
        result = await self.run_job(REQUEST, 'error')
        initial, corrected, stroke = contact
        self.assertAlmostEqual(initial[0], .42)
        self.assertAlmostEqual(corrected[0], .428)
        self.assertAlmostEqual(stroke[0], .425)
        self.assertAlmostEqual(stroke[2], -.449)
        self.assertTrue(result['motion_blocked'] and result['recovery_required'])
        self.assertTrue(self.a.press.blocked)

    async def _check_rigid_press(self, dz, *, pre_lag=0., dx=.002, blocked=False):
        await self.run_job(OBSERVE)
        moves, held = [], []

        def contact(title, reply):
            if title != MOVE:
                return
            moves.append(self.ws.pos[2])
            self.ws.pos = self.ws.pos.copy()  # Keep the requested position intact.
            if abs(moves[-1] + .437) < 1e-8:
                self.ws.pos[2] += pre_lag
            elif moves[-1] < -.448:
                self.ws.pos[0] += dx
                self.ws.pos[2] += dz
                self.ws.pos[4:6] = [math.cos(.008), math.sin(.008)]  # 0.016 rad

        async def tick(delay):
            if delay == .05:  # Only the hold uses 50 ms ticks.
                held.append(len(moves))
            await self.ws.sleep(delay)

        self.ws.fault = contact
        with patch.object(motion, 'sleep', tick):
            result = await self.run_job(dict(REQUEST, press_depth_mm=6), 'error' if blocked else 'completed')
        expected = [-.395, -.437, -.451]  # Approach, pre-contact, single nominal 14 mm press.
        if blocked:
            self.assertTrue(result['motion_blocked'] and result['recovery_required'])
            self.assertTrue(self.a.press.blocked)
            self.assertIsNotNone(self.a.press.active)
            self.assertFalse(held)
        else:
            self.assertTrue(result['press_motion_completed'] and result['return_completed'])
            self.assertFalse(result['motion_blocked'] or result['press_verified'])
            self.assertEqual(set(held), {3})
            expected.extend([-.395, -.12])  # Retract, return.
        self.assertEqual(len(moves), len(expected))
        for actual, z in zip(moves, expected):
            self.assertAlmostEqual(actual, z)

    async def test_rigid_contact_holds_retracts_and_returns(self):
        await self._check_rigid_press(.0112)

    async def test_rigid_contact_outside_old_15_mm_sphere(self):
        # Measured pre-contact is 4 mm high: 18 mm available, 2 mm actual descent.
        await self._check_rigid_press(.016, pre_lag=.004)

    async def test_stationary_press_never_retries(self):
        await self._check_rigid_press(.014, dx=0., blocked=True)

    async def test_press_rejects_downward_overshoot_above_floor(self):
        await self._check_rigid_press(-.007, blocked=True)

    async def test_press_rejects_excessive_xy_error(self):
        await self._check_rigid_press(0., dx=.0105, blocked=True)

    async def test_cancel_press_or_hold_needs_read_only_recovery(self):
        for phase in (.1, .05):  # End-of-stroke feedback wait vs. dwell tick.
            await self.run_job(OBSERVE)
            count = []

            async def tick(delay):
                if not count and self.ws.pos[2] < -.448 and delay == phase:
                    count.append(len(self.reader.commands))
                    await self.a.execute_tool(PRESS, dict(action='cancel'))
                await self.ws.sleep(delay)

            with patch.object(motion, 'sleep', tick):
                result = await self.run_job(REQUEST, 'cancelled')
            self.assertTrue(result['recovery_required'])
            callbacks = self.post.call_count
            unconfirmed = await self.a.execute_tool(PRESS, dict(action='recover'))
            self.assertEqual(unconfirmed['code'], 'CONFIRMATION_REQUIRED')
            self.assertIsNotNone(self.a.press.active)
            recovered = await self.a.execute_tool(PRESS, dict(action='recover', confirm_recovery=True))
            self.assertTrue(recovered['ok'], recovered)
            self.assertIsNone(self.a.press.active)
            self.assertEqual(count, [len(self.reader.commands)])
            self.assertEqual(callbacks, self.post.call_count)
            self.assertNotIn(CLAW, [m['title'] for m in self.reader.commands])
            self.ws.pos[2] = -.12  # Simulated operator cleared the contact before the next trial.

    async def test_peer_observe_invalidates_both_directions(self):
        await self.a.execute_tool(PICK, dict(action='start', input_topics=list(ip.TOPICS)))
        await self.run_job(OBSERVE)
        await self.run_job(OBSERVE, name=PICK)
        self.assertIsNone(self.a.press.observation)

        def empty(title, reply):
            if title == CLAW:
                self.ws.opening = 0

        self.ws.fault = empty
        await self.run_job(OBSERVE)
        self.assertIsNone(self.a.pick_place.observation)
        self.assertEqual(self.reader.commands[-1]['data']['left_opening'], 0)

    async def test_workbench_and_vision_motions_exclude_each_other(self):
        a = self.a
        await a.execute_tool(PICK, dict(action='start', input_topics=list(ip.TOPICS)))
        a.publisher.feed(time.time())
        with patch.object(a.reset, 'load', side_effect=HomeFileMissingError):
            for action, start in [('raise_to_workbench', self.ws.q), ('reset', Q)]:
                self.ws.q = start
                self.ws.tick()
                for name in (PICK, PRESS):
                    with self.subTest(action=action, vision=name):
                        with patch.object(a.vision_motions[name], 'active', {'state': 'moving'}):
                            with self.assertRaisesRegex(ValueError, 'Vision motion'):
                                await a.execute_tool('arm_control', dict(action=action))
                        with patch.object(a.motion, 'active', dict(action=action, state='moving')):
                            result = await a.execute_tool(name, OBSERVE)
                            self.assertIn('Arm, head or gripper busy', result['message'])
                            self.assertFalse(result['motion_sent'])
        self.assertFalse(self.reader.commands)
        self.post.assert_not_called()

    async def test_two_way_exclusion(self):
        a = self.a
        await a.execute_tool(PICK, dict(action='start', input_topics=list(ip.TOPICS)))
        await asyncio.sleep(.06)
        owners = [a.motion, a.head, a.grippers['gripper_left'], a.pick_place]
        for owner in owners:
            with patch.object(owner, 'active', {}):
                self.assertEqual((await a.execute_tool(PRESS, OBSERVE))['state'], 'error')
        with patch.object(a.walk, 'task', asyncio.current_task()):
            self.assertEqual((await a.execute_tool(PRESS, OBSERVE))['state'], 'error')
        with patch.object(a.press, 'active', {}):
            self.assertEqual((await a.execute_tool(PICK, OBSERVE))['state'], 'error')
            for tool, args in [('arm_control', dict(action='move', joint=[0.]*14)),
                               ('move_head', dict(pitch_deg=0, yaw_deg=0)),
                               ('gripper', dict(side='left', opening_mm=50, speed=50, force=30)),
                               ('loco_leg', dict(action='stand_up'))]:
                with self.subTest(tool=tool), self.assertRaisesRegex(ValueError, 'Vision'):
                    await a.execute_tool(tool, args)
        self.assertFalse(self.reader.commands)
        self.post.assert_not_called()

    async def test_unverified_tls_and_unmatched_ack(self):
        with patch.object(self.a, "core_ssl", True):
            self.assertEqual((await self.a.execute_tool(PRESS, OBSERVE))['state'], 'error')
        self.post.assert_not_called()
        self.reply.json.side_effect = None
        with patch('device.asyncio.sleep', AsyncMock()):
            for body in (dict(ok=True), dict(ok=True, action_id='wrong')):
                self.reply.json.return_value = body
                self.assertFalse(await self.a._report_completion(PRESS, 'abc', 'completed', {}))
