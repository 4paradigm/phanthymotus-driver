"""Motion failure diagnostics stay in the driver, not in ACP or MCP."""
import asyncio
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, mock_open, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pick_place import PickPlacePlugin
from pick_place.inputs import topic_in
from pick_place.press_button import PressButtonPlugin


class PickPluginTests(unittest.IsolatedAsyncioTestCase):
    async def test_offline_right_discovery_never_authorizes_motion(self):
        adapter = SimpleNamespace(reader=SimpleNamespace(connected=False), publisher=Mock())
        for cls in (PickPlacePlugin, PressButtonPlugin):
            with self.subTest(card=cls.name), patch.object(Path, 'open', mock_open(read_data=b'{"arm":"right"}')):
                card = cls(adapter)
                right = topic_in('right', card.require_objects)
                self.assertEqual(card.tool()['topic_in'], right)
                info = await card.dispatch(dict(action='start', input_topics=[p['topic'] for p in right]))
                self.assertEqual(info['topic_in'], right)
                self.assertFalse(info['configured'])
                result = await card.dispatch(dict(action='observe', confirm_motion=True))
                self.assertEqual(result['state'], 'error')
                self.assertIs(result['motion_sent'], False)
                await card.close()

    async def test_right_metadata_binding_and_miswiring(self):
        reader = SimpleNamespace(connected=True, ws=SimpleNamespace(closed=False), configuration={'mode': 'upper_limb'})
        rgb, depth = Mock(epoch=1, generation=2), Mock(epoch=3, generation=4)
        rgb.info.return_value = depth.info.return_value = {'available': True}
        depth.camera_meta.return_value = {'serial': 'right-device'}
        adapter = SimpleNamespace(reader=reader, publisher=Mock(), cameras={'camera_right': rgb},
                                  depth_cameras={'camera_right_depth': depth})

        def load(device, resolve, *, overrides):
            self.assertEqual(overrides, {})
            self.assertIs(device, reader)
            self.assertIs(resolve('right'), depth.camera_meta.return_value)
            return {'arm': 'right'}

        for cls in (PickPlacePlugin, PressButtonPlugin):
            with self.subTest(card=cls.name), patch('pick_place.load_config', side_effect=load):
                card = cls(adapter)
                right, left = (topic_in(side, card.require_objects) for side in ('right', 'left'))
                self.assertEqual((await card.dispatch({'action': 'info'}))['topic_in'], right)
                await card.dispatch(dict(action='start', input_topics=[p['topic'] for p in right]))
                self.assertEqual(card.inputs.side, 'right')
                with patch.object(card.inputs, 'require_ready') as ready:
                    self.assertEqual(card._binding(card._config())[-4:], (1, 2, 3, 4))
                    ready.assert_called_once_with({'arm': 'right'})
                info = await card.dispatch(dict(action='start', input_topics=[p['topic'] for p in left]))
                self.assertEqual(info['topic_in'], left)
                with self.assertRaisesRegex(ValueError, 'do not match the configured arm'):
                    card._binding(card._config())
                with patch('pick_place.Motion') as motion:
                    result = await card.dispatch(dict(action='observe', confirm_motion=True))
                    self.assertIs(result['motion_sent'], False)
                    self.assertEqual(result['state'], 'error')
                    motion.assert_not_called()
                await card.close()

    async def test_endpoint_error_is_logged_only(self):
        detail = 'MoveP residual 6.5 mm / 0.021 rad'
        report = AsyncMock(return_value=True)
        card = PressButtonPlugin(SimpleNamespace(_report_completion=report))
        error = ValueError(detail + '\r\n\tforged' + 'x' * 300)
        motion = SimpleNamespace(press=AsyncMock(side_effect=error), motion_sent=True,
                                 motion_blocked=True, holding_object_possible=False)
        job = card.active = dict(action='press', action_id='press-42', state='admitted', motion=motion,
                                 cancel=asyncio.Event(), binding=({'serial': 'private-device'},))
        with (patch.object(card, '_check'), patch('pick_place.press_button.plan_press'),
              self.assertLogs('tron2', level='WARNING') as logs):
            await card._run(job, motion, {'_trace_id': 'private-trace'}, {'id': 'obs', 'depth': b'private-image'})

        record, = logs.records
        self.assertIsNone(record.exc_info)
        self.assertEqual(record.levelname, 'WARNING')
        self.assertEqual(record.getMessage().split('ValueError: ')[1], (detail + ' forged' + 'x' * 300)[:240])
        for field in ('press_button', 'press-42', 'pressing', 'ValueError', detail):
            self.assertIn(field, record.getMessage())
        self.assertNotIn('private-', record.getMessage())
        report.assert_awaited_once()
        name, action_id, status, result = report.await_args.args
        self.assertEqual((name, action_id, status), ('press_button', 'press-42', 'error'))
        self.assertEqual(result['message'], 'Action interrupted or checks failed; do not retry automatically')
        info = await card.dispatch({'action': 'info'})
        self.assertEqual(info['last_result']['result'], result)
        public = json.dumps([result, info])
        for field in ('private-', 'ValueError', detail):
            self.assertNotIn(field, public)

    async def test_cancel_is_info_but_timeout_is_warning(self):
        for timed_out, status, level in ((False, 'cancelled', 'INFO'), (True, 'error', 'WARNING')):
            with self.subTest(timed_out=timed_out):
                report = AsyncMock(return_value=True)
                card = PressButtonPlugin(SimpleNamespace(_report_completion=report))
                motion = SimpleNamespace(motion_sent=False, motion_blocked=False, holding_object_possible=False)
                job = dict(action='observe', action_id='observe-42', state='admitted', cancel=asyncio.Event(),
                           timed_out=timed_out)
                job['cancel'].set()
                with self.assertLogs('tron2', level='INFO') as logs:
                    await card._run(job, motion, {}, None)
                record, = logs.records
                self.assertEqual(record.levelname, level)
                self.assertIn('CancelledError', record.getMessage())
                self.assertEqual(report.await_args.args[2], status)
