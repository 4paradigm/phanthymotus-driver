"""Three-stage reset admission and offline, feedback-verified ACP completion."""
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from completion import ArmCompletion
from state import joint_state
from vendor import RobotReader
from workbench import DEFAULT_NATURAL_HOME_Q, WORKBENCH_READY_Q, plan_reset_stages
from test_sensors import info, joints, settings


class FeedbackReader(RobotReader):
    q = WORKBENCH_READY_Q

    def sample(self, name):
        if name == 'joint_state':
            self.joints_at = time.monotonic()
            self.joints_received = time.time()
            self.joints = joint_state(joints(q=[*self.q, 0., 0.], timestamp=self.joints_at))
        return super().sample(name)


class RetractCompletionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.reader = FeedbackReader(settings())
        self.reader.accept_info(info())
        self.reader.ws = SimpleNamespace(closed=False)
        self.reader.send_movej = AsyncMock(side_effect=self.send)
        self.motion = ArmCompletion(self.reader, AsyncMock(return_value=True))
        self.addAsyncCleanup(self.motion.close)
        self.sent = []
        plan = plan_reset_stages(dict(current_q=self.reader.q, target_q=DEFAULT_NATURAL_HOME_Q,
                                      duration_seconds=4.), high_retract=True)
        self.stages = [dict(s, duration=.1) for s in plan['stages']]
        self.details = {key: plan[key] for key in ('routed_via_high_retract', 'routed_via_intermediate',
                                                   'stages_total', 'target_pose')}

    async def send(self, target, duration):
        job = self.motion.active
        self.sent.append((job['action_id'], job['completed_stages'], target))
        self.reader.q = target
        return {'status': 'accepted', 'motion_sent': True}

    async def test_one_parent_verifies_each_stage_before_sending_next(self):
        accepted = await self.motion.dispatch_stages('reset', self.stages, self.details)
        action_id = accepted['action_id']
        self.assertFalse(accepted['reset_verified'])
        await self.motion.task
        self.assertEqual(self.sent, [(action_id, i, stage['target_q']) for i, stage in enumerate(self.stages)])
        self.motion.report.assert_awaited_once()
        key, status, result = self.motion.report.await_args.args
        self.assertEqual((key, status, result['completed_stages']), (action_id, 'completed', 3))
        self.assertTrue(result['reset_verified'] and result['at_home'])
        self.assertIsNone(self.motion.active)

    async def test_second_ack_failure_blocks_home_and_keeps_owner(self):
        async def fail_second(target, duration):
            reply = await self.send(target, duration)
            return {'status': 'ack_unverified'} if len(self.sent) == 2 else reply

        self.reader.send_movej.side_effect = fail_second
        accepted = await self.motion.dispatch_stages('reset', self.stages, self.details)
        await self.motion.task
        self.assertEqual(len(self.sent), 2)
        self.motion.report.assert_awaited_once()
        key, status, result = self.motion.report.await_args.args
        self.assertEqual((key, status, result['completed_stages']), (accepted['action_id'], 'error', 1))
        self.assertFalse(result['reset_verified'])
        self.assertEqual(self.motion.active['state'], 'blocked_requires_operator_check')

    async def test_only_the_named_high_retract_reset_can_have_three_stages(self):
        high, intermediate, home = self.stages
        for action, stages, details in (
            ('raise_to_workbench', self.stages, self.details),
            ('reset', self.stages, None),
            ('reset', self.stages, {}),
            ('reset', self.stages, dict(self.details, routed_via_high_retract=1)),
            ('reset', [intermediate, high, home], self.details),
            ('reset', [high, intermediate, dict(home, label='end')], self.details),
            ('reset', [high, intermediate, dict(home, target_pose='home')], self.details),
            ('reset', [high, intermediate, dict(home, target_q=[])], self.details),
            ('reset', [*self.stages, home], self.details),
        ):
            with self.subTest(action=action, stages=stages, details=details), self.assertRaises(ValueError):
                await self.motion.dispatch_stages(action, stages, details)
        self.reader.send_movej.assert_not_called()
        self.motion.report.assert_not_called()
        self.assertIsNone(self.motion.active)
