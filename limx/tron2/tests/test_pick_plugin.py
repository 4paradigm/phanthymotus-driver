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
        motion = SimpleNamespace(press=AsyncMock(side_effect=ValueError(detail)), motion_sent=True,
                                 motion_blocked=True, holding_object_possible=False)
        job = card.active = dict(action='press', action_id='press-42', state='admitted', motion=motion,
                                 cancel=asyncio.Event(), binding=({'serial': 'private-device'},))
        with (patch.object(card, '_check'), patch('pick_place.press_button.plan_press'),
              self.assertLogs('tron2', level='WARNING') as logs):
            await card._run(job, motion, {'_trace_id': 'private-trace'}, {'id': 'obs', 'depth': b'private-image'})

        record, = logs.records
        self.assertIsNone(record.exc_info)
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
