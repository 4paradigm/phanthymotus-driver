import sys
import threading
import time
import unittest
from contextlib import nullcontext
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from common.vendor_runtime import DriverBundle
from agilex.piper.trajectory import arm, card
from agilex.piper.completion import ActionCompletions
from agilex.piper.trajectory.continuous import SAMPLES, offsets, plan, tip_mm

START = (-1.866, 72.992, -68.108, 4.279, 4.65, -7.444)
BOUNDS = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120)]


class TestEight(unittest.TestCase):
    def setUp(self):
        self.q = START
        self.moving = 0
        arm = Mock(spec=["GetArmStatus", "EndPoseCtrl", "MotionCtrl_2", "JointCtrl"])
        arm.GetArmStatus.side_effect = lambda: NS(time_stamp=time.time(), arm_status=NS(motion_status=self.moving))
        driver = Mock(can_name='can_b', arm=arm, _send_lock=threading.Lock())
        self.mode = 'CAN_CTRL'
        driver.get_state.side_effect = lambda: NS(
            feedback_time=time.time(), joints_deg=self.q,
            enabled=[True]*6, error_code=0, motor_faults=[], arm_status='NORMAL',
            teach_status='DISABLED', control_mode=self.mode)
        driver.firmware.return_value = 'S-V1.8-5'
        driver._bounded_target.side_effect = lambda q: q

        def follow(*raw):
            self.q = tuple(x/1000 for x in raw)
            self.mode = 'CAN_CTRL'

        arm.JointCtrl.side_effect = follow
        self.driver = driver
        driver.joint_bounds_deg.return_value = BOUNDS
        self.runtime = Mock(config={'can_interface': 'can_b'}, cancel=threading.Event())
        self.runtime.operation.return_value = nullcontext()
        self.runtime.connected.return_value = driver
        self.runtime.last_actions = {}
        self.runtime.completions = ActionCompletions(self.runtime)
        self.runtime.completions.RESPONSE_GRACE = 0.
        self.arm = arm
        self.plugin = card.Card(self.runtime)
        self.bundle = DriverBundle([self.plugin])

    def call(self, action, **args):
        return self.bundle.dispatch(card.NAME, {'action': action, **args})

    def test_status_is_passive(self):
        self.runtime.read_monitor_snapshot.return_value = dict(
            motion_enabled=True, connected=False, fresh=False)
        status = self.call('get_status')
        self.assertTrue(status['motion_enabled'])
        self.assertFalse(status['connected'])
        self.runtime.connected.assert_not_called()

    def test_teaching_requires_explicit_handoff(self):
        self.mode = 'TEACHING_MODE'
        self.assertEqual(self.call('exit_teaching_and_hold')['state'], 'blocked')
        self.assertEqual(self.call('draw_eight', take_control='true')['state'], 'blocked')
        self.call('draw_eight')
        self.assertEqual(self.finish()['reason'], 'teaching_handoff_required')
        self.arm.MotionCtrl_2.assert_not_called()

    def test_exit_only_holds_measured_joints(self):
        self.mode = 'TEACHING_MODE'
        task = self.call('exit_teaching_and_hold', take_control=True)
        result = self.finish()
        self.assertEqual(result['task_id'], task['task_id'])
        self.assertEqual(result['confirmed_mode'], 'CAN_CTRL')
        self.assertTrue(result['executed'])
        self.arm.JointCtrl.assert_called_with(*(round(v*1000) for v in START))
        self.arm.EndPoseCtrl.assert_not_called()
        self.arm.MotionCtrl_2.reset_mock()
        self.call('exit_teaching_and_hold', take_control=True)
        self.assertFalse(self.finish()['executed'])
        self.arm.MotionCtrl_2.assert_not_called()

    def test_draw_uses_post_switch_origin(self):
        self.mode = 'TEACHING_MODE'
        shifted = (START[0]+.05, *START[1:])
        follow = self.arm.JointCtrl.side_effect

        def switch(*raw):
            if self.mode == 'TEACHING_MODE':
                self.q = shifted
                self.mode = 'CAN_CTRL'
            elif self.plugin.result.get('stage') == 'drawing':
                follow(*raw)

        self.arm.JointCtrl.side_effect = switch
        with patch.object(card, 'plan', wraps=plan) as planner:
            self.call('draw_eight', take_control=True)
            result = self.finish(17)
        self.assertEqual(planner.call_args.args[0], shifted)
        self.assertEqual(result['state'], 'completed', result)
        self.assertEqual(result['points_sent'], SAMPLES)
        self.assertEqual(self.q, shifted)

    def test_unsupported_firmware_does_not_move(self):
        self.mode = 'TEACHING_MODE'
        self.runtime.connected.return_value.firmware.return_value = 'unknown'
        self.call('draw_eight', take_control=True)
        self.assertIn('firmware', self.finish()['reason'])
        self.arm.MotionCtrl_2.assert_not_called()
        self.arm.EndPoseCtrl.assert_not_called()

    def test_cancel_during_switch_never_draws(self):
        self.mode = 'TEACHING_MODE'
        self.arm.MotionCtrl_2.side_effect = lambda *args: self.call('cancel_execution')
        self.call('draw_eight', take_control=True)
        self.assertEqual(self.finish()['state'], 'stop_unconfirmed')
        self.arm.EndPoseCtrl.assert_not_called()

    def finish(self, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            result = self.call('execution_status')
            if result['state'] not in ('running', 'stopping'):
                return result
            time.sleep(.005)
        self.fail('missing terminal result')

    def test_draw(self):
        task = self.call('draw_eight')
        self.assertFalse(task['executed'])
        self.assertEqual(self.call('draw_eight')['reason'], 'trajectory_busy')
        result = self.finish(17)
        self.assertEqual(result['state'], 'completed', result)
        self.assertEqual(result['points_sent'], SAMPLES)
        self.assertEqual(result['action_id'], task['task_id'])
        self.assertEqual(self.q, START)
        self.arm.EndPoseCtrl.assert_not_called()
        commands = [tuple(v/1000 for v in c.args) for c in self.arm.JointCtrl.call_args_list]
        self.assertEqual(commands, plan(START, BOUNDS))
        self.assertTrue(all(c.args[1] == 1 for c in self.arm.MotionCtrl_2.call_args_list))
        self.assertEqual(self.runtime.completions.snapshot()[-1]['status'], 'completed')

    def test_recorded_pose_full_eight(self):
        q = np.array([START, *plan(START, BOUNDS)])
        xyz = np.array([tip_mm(row) for row in q]) - tip_mm(START)
        self.assertLess(np.max(np.linalg.norm(xyz[1:] - offsets(), axis=1)), .03)
        np.testing.assert_allclose(np.ptp(xyz, axis=0), [100, 0, 150], atol=.1)
        np.testing.assert_allclose(q[[100, 200]], [START, START], atol=.0005)
        self.assertTrue(np.all(xyz[1:100, 2] > 0))
        self.assertTrue(np.all(xyz[101:200, 2] < 0))
        # Extremes are geometric events, not fixed frame numbers during a ramp.
        for loop in (xyz[:101], xyz[100:]):
            self.assertLess(np.argmax(loop[:, 0]), np.argmin(loop[:, 0]))
            self.assertAlmostEqual(loop[:, 0].max(), 50, delta=.05)
            self.assertAlmostEqual(loop[:, 0].min(), -50, delta=.05)
        self.assertLess(np.max(np.abs(np.diff(q, axis=0))), 1.)
        self.assertTrue(np.all(np.ptp(q[:, 3:], axis=0) == 0))
        rotations = np.array([arm.fk(np.radians(row))[-1][1] for row in q])
        cosines = (np.sum(rotations * rotations[0], axis=(1, 2)) - 1) / 2
        self.assertGreater(np.min(cosines), np.cos(np.radians(12)))

    def test_delayed_feedback_while_controller_reports_moving(self):
        pending = []
        read = self.driver.get_state.side_effect

        def receive(*raw):
            self.moving = 1
            pending.append((time.perf_counter() + .08, tuple(v/1000 for v in raw)))

        def state():
            while pending and pending[0][0] <= time.perf_counter():
                self.q = pending.pop(0)[1]
            if not pending and self.arm.JointCtrl.call_count == SAMPLES:
                self.moving = 0
            return read()

        self.driver.get_state.side_effect = state
        self.arm.JointCtrl.side_effect = receive
        self.call('draw_eight')
        result = self.finish(17)
        self.assertEqual(result['state'], 'completed', result)
        self.assertEqual(self.arm.JointCtrl.call_count, SAMPLES)
        self.assertEqual(self.q, START)
        self.assertFalse(pending)

    def test_no_permission(self):
        self.runtime.require_motion_permission.side_effect = RuntimeError('disabled')
        self.call('draw_eight')
        self.assertEqual(self.finish()['reason'], 'disabled')
        self.runtime.connected.assert_not_called()

    def test_wrong_arm(self):
        self.runtime.config['can_interface'] = 'can_a'
        self.call('draw_eight')
        self.assertEqual(self.finish()['reason'], 'expected_can_b')
        self.arm.EndPoseCtrl.assert_not_called()
        self.arm.JointCtrl.assert_not_called()

    def test_disabled_trajectory(self):
        self.runtime.config['trajectory'] = {'execution_enabled': False}
        self.call('draw_eight')
        self.assertEqual(self.finish()['reason'], 'trajectory_execution_disabled')
        self.runtime.connected.assert_not_called()

    def test_cancel(self):
        self.arm.JointCtrl.side_effect = lambda *q: self.call('cancel_execution')
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['state'], 'cancelled')
        self.assertTrue(result['hold_confirmed'])
        self.assertTrue(result['hold_submitted'])
        self.assertEqual(result['points_sent'], 1)
        self.assertEqual(self.arm.JointCtrl.call_count, 2)
        self.assertEqual(self.arm.JointCtrl.call_args.args, tuple(round(q*1000) for q in START))

    def test_stall(self):
        self.arm.JointCtrl.side_effect = None
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['state'], 'failed')
        self.assertIn('joint_stalled', result['reason'])
        self.assertLess(result['points_sent'], SAMPLES)
        self.assertTrue(result['hold_confirmed'])
        self.assertEqual(self.arm.JointCtrl.call_count, result['points_sent']+1)

    def test_hold_without_stationary_feedback_is_unconfirmed(self):
        def cancel(*raw):
            self.call('cancel_execution')
            self.moving = 1
        self.arm.JointCtrl.side_effect = cancel
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['state'], 'stop_unconfirmed')
        self.assertTrue(result['hold_submitted'])
        self.assertFalse(result['hold_confirmed'])

    def test_invalid_lower_loop_never_starts(self):
        self.driver.joint_bounds_deg.return_value = [*BOUNDS[:2], (-170, -60), *BOUNDS[3:]]
        self.call('draw_eight')
        result = self.finish()
        self.assertIn('joint_limit', result['reason'])
        self.assertEqual(result['points_sent'], 0)
        self.arm.MotionCtrl_2.assert_not_called()

    def test_frozen_feedback_no_next_point(self):
        def freeze(*raw):
            frozen = self.driver.get_state()
            self.driver.get_state.side_effect = lambda: frozen
            self.arm.JointCtrl.side_effect = None
        self.arm.JointCtrl.side_effect = freeze
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['reason'], 'trajectory_feedback_stale')
        self.assertLessEqual(result['points_sent'], 2)
        self.assertFalse(result['hold_confirmed'])

    def test_registration(self):
        with patch.dict(sys.modules, {'fcntl': Mock()} if sys.platform == 'win32' else {}):
            from agilex.piper.device import build_plugins
            plugins = build_plugins({'trajectory': {'enabled': True}}, 'test', None)
            bundle = DriverBundle(plugins)
            self.addCleanup(bundle.stop_all)
            self.assertEqual(bundle.dispatch(card.NAME, {'action': 'start'})['state'], 'ready')
            self.assertIsNone(plugins[0].driver)
            with plugins[0].operation(card.NAME, 'draw_eight'):
                self.assertTrue(plugins[0].stop_motion()['operation_stopping'])
                self.assertTrue(plugins[0].cancel.is_set())
