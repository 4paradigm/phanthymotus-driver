"""Offline Adapter -> three ROS callbacks -> RGB-D plan -> vendor wire -> ACP."""
import asyncio
import json
import os
import ssl
import tempfile
import time
import unittest
import zlib
from unittest.mock import AsyncMock, MagicMock, patch

from device import Adapter
from gripper import raw_from_mm
from pick_place.inputs import TOPIC_IN
from test_pick_geometry import bridge_meta, observation, profile
from test_pick_inputs import FakeBus
from test_pick_motion import fake_robot
from test_sensors import settings

TOOL = 'vision_pick_and_drop'
CLAW = 'request_set_limx_2fclaw_cmd'


class PickIntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_observe_then_transfer_once(self):
        await self.exercise()

    async def test_transfer_cancel_before_and_after_close(self):
        for title in ('request_movep', CLAW):
            with self.subTest(cancel_at=title):
                await self.exercise(title)

    async def exercise(self, cancel_at=None):
        cfg, scene = profile(), observation()
        cfg.update(table_z_m=-.47, table_z_min_m=-.46)
        with tempfile.NamedTemporaryFile('w') as file, fake_robot() as reader, patch.dict(
                os.environ, TRON2_VISION_PICK_AND_DROP_CONFIG=file.name, AGENT_CORE_URL='https://core.invalid'):
            json.dump(cfg, file)
            file.flush()
            # Lower both synthetic TCPs with the workbench, preserving the RGB-D scene.
            reader.ws.pos[2] = scene['tcp'][2] = -.12
            reader.ws.pos[9] = scene['right_tcp'][2] = -.12
            await self.run_transfer(reader, cfg, scene, cancel_at)

    async def run_transfer(self, reader, cfg, scene, cancel_at):
        bus, session = FakeBus(), MagicMock(closed=False)
        response = session.post.return_value.__aenter__.return_value
        response.status = 200
        response.json = AsyncMock(side_effect=lambda: {
            'ok': True, 'action_id': session.post.call_args.kwargs['json']['action_id']})
        cards = ['joints', 'arm_control', 'gripper', 'camera_left', 'camera_left_depth', TOOL]
        driver = Adapter(lambda *a: None, settings(enabled_cards=cards), reader, session)
        driver.core_ssl = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        driver.publisher = bus
        rgb, depth = driver.cameras['camera_left'], driver.depth_cameras['camera_left_depth']
        depth.meta = bridge_meta(cfg)
        raw = (scene['aligned_depth'] * 1000).round().astype('<u2')
        packet = zlib.compress(raw.tobytes())
        objects = [{'name': 'cube', 'position': [0., 0.], 'confidence': .95}]
        timer = None

        def feed():
            nonlocal timer
            for camera in (rgb, depth):
                camera.active = True
                camera.last_frame_at = time.monotonic()
            bus.feed(rgb_size=scene['rgb_size'], depth=packet, objects=objects if reader.commands else [])
            timer = asyncio.get_running_loop().call_later(.04, feed)

        async def complete(args, interrupt=None):
            if interrupt:
                sent = asyncio.Event()
                reader.ws.fault = lambda title, _: sent.set() if title == interrupt else None
            before = session.post.call_count
            pending = await driver.execute_tool(TOOL, args)
            self.assertEqual(pending['state'], 'running', pending)
            if interrupt:
                await asyncio.wait_for(sent.wait(), 3)
                self.assertEqual(reader.commands[-1]['title'], interrupt)
                count = len(reader.commands)
                reads = []
                reader.ws.fault = lambda title, _: reads.append(title)
                stopped = await driver.execute_tool(TOOL, dict(action='cancel'))
                self.assertIs(stopped['holding_object_possible'], interrupt == CLAW)
            await asyncio.wait_for(driver.pick_place.task, 10)
            self.assertEqual(session.post.call_count, before + 1)
            acp = json.loads(json.dumps(session.post.call_args.kwargs['json'], allow_nan=False))
            self.assertEqual((acp['tool'], acp['action_id'], acp['status']),
                             (TOOL, pending['action_id'], 'cancelled' if interrupt else 'completed'), acp)
            if interrupt:
                held = interrupt == CLAW
                self.assertIs(acp['result']['recovery_required'], held)
                self.assertIs(driver.pick_place.active is not None, held)
                if held:
                    self.assertEqual(reader.commands[-1]['data']['left_opening'], raw_from_mm(cfg['close_mm']))
                    reads.clear()
                    recovered = await driver.execute_tool(TOOL, dict(action='recover', confirm_recovery=True))
                    self.assertTrue(recovered['ok'], recovered)
                    self.assertFalse(recovered['motion_sent'])
                self.assertIn('request_get_limx_2fclaw_state', reads)
                self.assertEqual(len(reader.commands), count)
                self.assertFalse(driver.pick_place.blocked)
                self.assertIsNone(driver.pick_place.active)
            return acp['result']

        try:
            topics = [i['topic'] for i in TOPIC_IN]
            started = await driver.execute_tool(TOOL, dict(action='start', input_topics=topics))
            self.assertEqual(started['state'], 'ready', started)
            feed()
            observed = await complete(dict(action='observe', confirm_motion=True))
            self.assertEqual(observed['objects'][0]['name'], 'cube')
            cmds = reader.commands
            self.assertEqual([c['title'] for c in cmds], ['request_movej', 'request_movej', CLAW])
            self.assertNotEqual(cmds[0]['data']['joint'], cfg['observation_q'])
            self.assertEqual(cmds[1]['data']['joint'], cfg['observation_q'])
            self.assertEqual(cmds[2]['data']['left_opening'], raw_from_mm(cfg['open_mm']))

            x, y = observed['objects'][0]['position']
            args = dict(action='grab_by', observation_id=observed['observation_id'], confirm_motion=True,
                        start_point_x=x, start_point_y=y, delta_x=40, delta_y=0)
            result = await complete(args, cancel_at)
            count = len(reader.commands)
            again = await driver.execute_tool(TOOL, args)
            self.assertEqual(again['code'], 'OBSERVATION_REQUIRED', again)
            self.assertFalse(again['motion_sent'])
            self.assertEqual((len(reader.commands), session.post.call_count), (count, 2))
            if cancel_at:
                return
            self.assertTrue(result['return_completed'] and result['observation_required'])
            cmds = reader.commands[3:]
            close, release = [i for i, c in enumerate(cmds) if c['title'] == CLAW]
            self.assertEqual([cmds[i]['data']['left_opening'] for i in (close, release)],
                             [raw_from_mm(cfg['close_mm']), raw_from_mm(cfg['open_mm'])])
            self.assertGreaterEqual(close, 2)
            pick, place = [cmds[i-1]['data']['pos'] for i in (close, release)]
            self.assertAlmostEqual(place[0] - pick[0], .04, places=5)
            for i, pos in ((close, pick), (release, place)):
                self.assertGreater(cmds[i-2]['data']['pos'][2], pos[2])
                self.assertGreater(cmds[i+1]['data']['pos'][2], pos[2])
            path = [c['data']['pos'] for c in cmds if c['title'] == 'request_movep']
            self.assertTrue(all(p[7:10] == scene['right_tcp'][:3] for p in path))
            for actual, expected in zip(path[-1][:3], scene['tcp'][:3]):
                self.assertAlmostEqual(actual, expected)
        finally:
            if timer:
                timer.cancel()
            await driver.pick_place.close()
