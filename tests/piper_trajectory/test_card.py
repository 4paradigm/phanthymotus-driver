import sys
import threading
import time
import unittest
from contextlib import nullcontext
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from agilex.piper.trajectory import card
from common.vendor_runtime import DriverBundle


class TestEight(unittest.TestCase):
    def setUp(self):
        self.origin = (300000, 25000, 280000, 10000, 20000, 30000)
        self.raw = self.origin
        arm = Mock(spec=["GetArmStatus", "GetArmEndPoseMsgs", "EndPoseCtrl", "MotionCtrl_2", "JointCtrl"])
        arm.GetArmStatus.side_effect = lambda: NS(time_stamp=time.time(), arm_status=NS(motion_status=0))
        arm.GetArmEndPoseMsgs.side_effect = lambda: NS(time_stamp=time.time(), end_pose=NS(**dict(zip(
            ('X_axis', 'Y_axis', 'Z_axis', 'RX_axis', 'RY_axis', 'RZ_axis'), self.raw))))
        arm.EndPoseCtrl.side_effect = lambda *raw: setattr(self, 'raw', raw)
        driver = Mock(can_name='can_b', arm=arm, _send_lock=threading.Lock())
        self.mode = 'CAN_CTRL'
        driver.get_state.side_effect = lambda: NS(
            feedback_time=time.time(), joints_deg=(30, 55, -65, 18, 50, -12),
            enabled=[True]*6, error_code=0, motor_faults=[], arm_status='NORMAL',
            teach_status='DISABLED', control_mode=self.mode)
        driver.firmware.return_value = 'S-V1.8-5'
        driver._bounded_target.side_effect = lambda q: q
        arm.JointCtrl.side_effect = lambda *q: setattr(self, 'mode', 'CAN_CTRL')
        driver.joint_bounds_deg.return_value = [(-180, 180)]*6
        self.runtime = Mock(config={'can_interface': 'can_b'}, cancel=threading.Event())
        self.runtime.operation.return_value = nullcontext()
        self.runtime.connected.return_value = driver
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
        self.arm.JointCtrl.assert_called_with(30000, 55000, -65000, 18000, 50000, -12000)
        self.arm.EndPoseCtrl.assert_not_called()
        self.arm.MotionCtrl_2.reset_mock()
        self.call('exit_teaching_and_hold', take_control=True)
        self.assertFalse(self.finish()['executed'])
        self.arm.MotionCtrl_2.assert_not_called()

    def test_draw_uses_post_switch_origin(self):
        self.mode = 'TEACHING_MODE'
        shifted = (301000, *self.origin[1:])

        def switch(*q):
            self.mode = 'CAN_CTRL'
            self.raw = shifted

        self.arm.JointCtrl.side_effect = switch
        with patch.object(card, 'DURATION', 0):
            self.call('draw_eight', take_control=True)
            result = self.finish()
        self.assertEqual(result['state'], 'completed')
        self.assertEqual(result['points_sent'], 80)
        self.assertEqual(self.raw, shifted)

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

    def finish(self):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            result = self.call('execution_status')
            if result['state'] not in ('running', 'stopping'):
                return result
            time.sleep(.005)
        self.fail('missing terminal result')

    def test_draw(self):
        with patch.object(card, 'DURATION', 0):
            self.assertFalse(self.call('draw_eight')['executed'])
            self.assertTrue(self.finish()['executed'])
        points = [c.args for c in self.arm.EndPoseCtrl.call_args_list]
        self.assertEqual(len(points), 80)
        self.assertEqual(points[39], self.origin)
        self.assertEqual(points[-1], self.origin)
        self.assertEqual([points[i][2] for i in (19, 59)], [355000, 205000])
        self.assertEqual([points[i][0] for i in (9, 29, 49, 69)], [350000, 250000]*2)
        self.assertTrue(all(p[1] == self.origin[1] and p[3:] == self.origin[3:] for p in points))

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

    def test_cancel(self):
        def cancel(*raw):
            self.call('cancel_execution')
        self.arm.EndPoseCtrl.side_effect = cancel
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['state'], 'cancelled')
        self.assertTrue(result['hold_confirmed'])
        self.assertTrue(result['hold_submitted'])
        self.assertEqual(result['points_sent'], 1)
        self.assertEqual(self.arm.EndPoseCtrl.call_args.args, self.origin)

    def test_no_arrival(self):
        self.arm.EndPoseCtrl.side_effect = None
        self.call('draw_eight')
        self.assertEqual(self.call('draw_eight')['reason'], 'trajectory_busy')
        result = self.finish()
        self.assertEqual(result['reason'], 'trajectory_tracking_timeout')
        self.assertEqual(result['points_sent'], 1)
        self.assertEqual(result['state'], 'failed')
        self.assertEqual(result['tracking']['pending_at_timeout'], ['position_error'])
        self.assertTrue(result['hold_confirmed'])

    def test_timeout_at_tenth_point_preserves_pre_hold_evidence(self):
        def follow_nine(*raw):
            if self.arm.EndPoseCtrl.call_count < 10:
                self.raw = raw

        self.arm.EndPoseCtrl.side_effect = follow_nine
        with patch.object(card, 'DURATION', 0):
            self.call('draw_eight')
            result = self.finish()
        self.assertEqual(result['points_sent'], 10)
        self.assertEqual(self.arm.EndPoseCtrl.call_count, 11)  # 10 targets + one measured hold
        self.assertEqual(self.arm.EndPoseCtrl.call_args.args, self.raw)
        evidence = result['tracking']
        self.assertEqual(evidence['point'], 10)
        self.assertEqual(evidence['last_pending'], ['position_error'])
        self.assertAlmostEqual(evidence['target_mm'][0], 350)
        self.assertAlmostEqual(evidence['target_mm'][2], 333.033, places=3)
        self.assertGreater(evidence['position_error_mm'], .5)
        self.assertFalse(result['executed'])

    def test_hold_without_stationary_feedback_is_unconfirmed(self):
        def cancel(*raw):
            self.call('cancel_execution')
            self.arm.GetArmStatus.side_effect = lambda: NS(
                time_stamp=time.time(), arm_status=NS(motion_status=1))

        self.arm.EndPoseCtrl.side_effect = cancel
        self.call('draw_eight')
        result = self.finish()
        self.assertEqual(result['state'], 'stop_unconfirmed')
        self.assertTrue(result['hold_submitted'])
        self.assertFalse(result['hold_confirmed'])

    def test_registration(self):
        with patch.dict(sys.modules, {'fcntl': Mock()} if sys.platform == 'win32' else {}):
            from agilex.piper.device import build_plugins
            plugins = build_plugins({'trajectory': {'enabled': True}}, 'test', None)
            bundle = DriverBundle(plugins)
            self.addCleanup(bundle.stop_all)
            self.assertEqual(bundle.dispatch(card.NAME, {'action': 'start'})['state'], 'idle')
            self.assertIsNone(plugins[0].driver)
            with plugins[0].operation(card.NAME, 'draw_eight'):
                self.assertTrue(plugins[0].stop_motion()['operation_stopping'])
                self.assertTrue(plugins[0].cancel.is_set())
