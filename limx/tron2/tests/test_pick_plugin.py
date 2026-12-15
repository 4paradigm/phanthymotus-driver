"""Motion failure diagnostics stay in the driver, not in ACP or MCP."""
import asyncio
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pick_place.press_button import PressButtonPlugin


class PickPluginTests(unittest.IsolatedAsyncioTestCase):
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
