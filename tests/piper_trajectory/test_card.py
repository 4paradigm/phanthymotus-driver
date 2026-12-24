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
        arm = Mock(spec=["GetArmStatus", "GetArmEndPoseMsgs", "EndPoseCtrl", "MotionCtrl_2"])
        arm.GetArmStatus.side_effect = lambda: NS(time_stamp=time.time(), arm_status=NS(motion_status=0))
        arm.GetArmEndPoseMsgs.side_effect = lambda: NS(time_stamp=time.time(), end_pose=NS(**dict(zip(
            ('X_axis', 'Y_axis', 'Z_axis', 'RX_axis', 'RY_axis', 'RZ_axis'), self.raw))))
        arm.EndPoseCtrl.side_effect = lambda *raw: setattr(self, 'raw', raw)
        driver = Mock(can_name='can_b', arm=arm, _send_lock=threading.Lock())
        driver.get_state.side_effect = lambda: NS(
            feedback_time=time.time(), joints_deg=(30, 55, -65, 18, 50, -12),
            enabled=[True]*6, error_code=0, motor_faults=[], arm_status='NORMAL',
            teach_status='DISABLED', control_mode='CAN_CTRL')
        driver.joint_bounds_deg.return_value = [(-180, 180)]*6
        self.runtime = Mock(config={'can_interface': 'can_b'}, cancel=threading.Event())
        self.runtime.operation.return_value = nullcontext()
        self.runtime.connected.return_value = driver
        self.arm = arm
        self.plugin = card.Card(self.runtime)
        self.bundle = DriverBundle([self.plugin])

    def call(self, action):
        return self.bundle.dispatch(card.NAME, {'action': action})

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
        self.assertEqual(result['state'], 'stop_unconfirmed')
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
