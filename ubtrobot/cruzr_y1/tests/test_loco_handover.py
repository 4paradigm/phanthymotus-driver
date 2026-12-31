"""底盘显式命令只能在 Y1 连续伺服确认停稳并交权后执行。"""
from concurrent.futures import ThreadPoolExecutor
import threading
import unittest
from unittest.mock import Mock, patch

from cards import BaseDrivePlugin, MotionGate
from controlled_spatial import ControlledSpatial
from base_servo import OWNER
from test_adapters import MappingWorker
import test_base_servo_stream as simulated


class HandoverTests(unittest.TestCase):
    def setUp(self):
        # 复用原厂 RPC 替身、模拟时钟及经过画布启动的真实卡。
        self.sim = sim = simulated.ServoTests()
        self.addCleanup(sim.doCleanups)
        sim.setUp()
        self.gate = sim.gate
        self.drive = BaseDrivePlugin({}, sim.worker, self.gate, Mock())
        pose = {'x': 1, 'y': 0, 'yaw': 0, 'map_uuid': 'm'}
        self.maps = MappingWorker({
            'spatial.resolve_tag': pose, 'spatial.resolve_map': {'map_uuid': 'm'},
            'spatial.get_pose': {'available': True, 'map_uuid': 'm'},
            'spatial.status': {'active_map_uuid': 'm'},
            'skills.status': {'state': 'succeeded'}})
        self.nav = ControlledSpatial({'max_speed_mps': .5}, self.maps, self.gate)
        self.nav.navigation.notify = Mock()

    def begin_motion(self):
        self.sim.activate()
        self.sim.send()
        self.sim.card._tick()
        self.assertEqual(['Drive'], self.writes())

    def writes(self):
        return [op for _, op, _ in self.sim.writes]

    def test_drive_handover_discards_pending_and_late_servo_frames(self):
        self.begin_motion()
        self.sim.send(seq=2)
        with patch('cards.threading.Thread') as thread:
            out = self.drive.dispatch('move', dict(confirm_motion=True, vx=.1, duration=1))
        self.assertEqual('moving', out['state'])
        self.assertEqual(out['action_id'], self.gate.owner)
        self.assertEqual(['Drive', 'Stop'], self.writes())
        info = self.sim.call('info')
        self.assertEqual('paused', info['state'])
        self.assertEqual('handover:base_drive.move', info['stop_reason'])
        self.assertIsNone(self.sim.card.stream.pending)
        ident, cancelled, _, velocity = thread.call_args.kwargs['args']
        self.drive._drive(ident, cancelled, velocity)
        self.sim.send(seq=3)
        self.sim.card._tick()
        self.assertEqual('error', self.sim.call('resume', confirm_motion=True)['state'])
        self.sim.call('stop')
        self.assertEqual(['Drive', 'Stop', 'Drive'], self.writes())
        self.assertEqual(ident, self.gate.owner)

    def test_relative_motion_uses_stationary_origin_and_releases_on_failed_odometry(self):
        self.begin_motion()
        args = dict(confirm_motion=True, x=1, y=0, yaw=0)
        def origin():
            self.assertEqual(['Drive', 'Stop'], self.writes())
            self.assertTrue(self.gate.owner.startswith('cruzr_move_'))
            raise ValueError('missing_odometry')
        with patch.object(self.drive, '_odom_pose', side_effect=origin), patch('cards.threading.Thread') as thread:
            self.assertEqual('missing_odometry', self.drive.dispatch('move_relative', args)['error'])
            thread.assert_not_called()
        self.assertIsNone(self.gate.owner)
        self.assertEqual('paused', self.sim.call('info')['state'])
        self.sim.call('resume', confirm_motion=True)
        self.sim.ms += 100
        self.sim.send(seq=2)
        self.sim.card._tick()
        with patch.object(self.drive, '_odom_pose', return_value=(2., 3., 0.)), patch('cards.threading.Thread') as thread:
            self.assertEqual('moving', self.drive.dispatch('move_relative', args)['state'])
            self.assertEqual((3., 3., 0.), thread.call_args.kwargs['args'][2])
        self.assertEqual(['Drive', 'Stop', 'Drive', 'Stop'], self.writes())

    def test_pose_and_tag_navigation_each_take_over_and_never_auto_resume(self):
        self.begin_motion()
        requests = [('navigate_to_pose', dict(x=1, y=0, yaw=0)), ('navigate_to_tag', dict(tag_name='desk'))]
        for count, (action, fields) in enumerate(requests, 1):
            if count == 2:
                self.assertTrue(self.sim.call('resume', confirm_motion=True)['armed'])
                self.sim.ms += 100
                self.sim.send(seq=2)
                self.sim.card._tick()
            with self.subTest(action=action), patch('cards.threading.Thread') as thread:
                out = self.nav.dispatch(action, dict(confirm_motion=True, **fields))
                self.assertEqual('running', out['state'])
                self.assertEqual(out['action_id'], self.gate.owner)
                self.assertEqual(['Drive', 'Stop'] * count, self.writes())
                self.assertEqual('paused', self.sim.call('info')['state'])
                self.assertEqual('error', self.sim.call('resume', confirm_motion=True)['state'])
                runner = thread.call_args.kwargs
                runner['target'](*runner['args'])
                self.assertIsNone(self.gate.owner)
                self.assertEqual('paused', self.sim.call('info')['state'])
        self.assertEqual(2, sum(method == 'skills.start' for method, _ in self.maps.calls))

    def test_dry_run_continues_without_any_stop_or_admission(self):
        self.sim.activate(dry=True)
        with patch('cards.threading.Thread'):
            out = self.drive.dispatch('move', dict(confirm_motion=True, vx=.1, duration=1))
        self.assertEqual(out['action_id'], self.gate.owner)
        self.sim.send()
        self.sim.card._tick()
        self.assertEqual(1, self.sim.call('info')['counts']['dry_run_frames'])
        self.sim.call('stop')
        self.assertEqual(out['action_id'], self.gate.owner)
        self.sim.worker.call.assert_not_called()

    def test_armed_session_without_drive_yields_without_braking(self):
        self.sim.activate()
        with patch('cards.threading.Thread'):
            out = self.drive.dispatch('move', dict(confirm_motion=True, vx=.1, duration=1))
        self.assertEqual(out['action_id'], self.gate.owner)
        self.assertEqual('paused', self.sim.call('info')['state'])
        self.assertEqual([], self.writes())

    def test_bad_inputs_unrelated_actions_and_cleanup_do_not_preempt(self):
        self.begin_motion()
        with patch('cards.threading.Thread') as thread:
            for card, action, args in (
                (self.drive, 'move', dict(duration=1)),
                (self.drive, 'move', dict(confirm_motion=True, vx=1., duration=1)),
                (self.drive, 'move_relative', dict(confirm_motion=True, x=1, y=0, yaw=181)),
                (self.nav, 'navigate_to_tag', dict(tag_name='desk', confirm_motion=1)),
                (self.nav, 'navigate_to_pose', dict(confirm_motion=True, x=float('nan'), y=0, yaw=0)),
                (self.nav, 'relocalize', dict(confirm_motion=True)),
            ):
                with self.subTest(action=action):
                    self.assertEqual('error', card.dispatch(action, args)['state'])
            self.drive.dispatch('stop_move', {})
            self.nav.dispatch('action_status', {})
            self.nav.dispatch('stop_nav', {})
            thread.assert_not_called()
        self.assertTrue(self.sim.call('info')['armed'])
        self.assertEqual(['Drive'], self.writes())

    def test_unconfirmed_stop_blocks_navigation_and_retains_ownership(self):
        self.begin_motion()
        self.sim.status['moving'] = True
        with patch('cards.threading.Thread') as thread:
            out = self.nav.dispatch('navigate_to_tag', dict(confirm_motion=True, tag_name='desk'))
            self.assertEqual('base_servo_stop_unconfirmed', out['error'])
            thread.assert_not_called()
        self.assertEqual(OWNER, self.gate.owner)
        self.assertIsNone(self.nav.navigation.active)
        self.sim.status['moving'] = False
        self.assertEqual('paused', self.sim.call('pause')['state'])
        self.assertIsNone(self.gate.owner)

    def test_other_owners_are_not_eligible_for_handover(self):
        for owner in ('cruzr_external_motion', 'cruzr_lift_test', 'cruzr_controlled_spatial_test'):
            self.gate.claim(owner)
            out = self.drive.dispatch('move', dict(confirm_motion=True, vx=.1, duration=1))
            self.assertEqual('base_busy:' + owner, out['error'])
            self.assertEqual(owner, self.gate.owner)
            self.gate.release(owner)
        self.sim.worker.call.assert_not_called()


class GateTests(unittest.TestCase):
    def test_gate_unlocked_but_reserved_across_pause_and_release(self):
        gate = MotionGate()
        released, complete = threading.Event(), threading.Event()
        def pause(reason):
            gate.release(OWNER)
            released.set()
            return complete.wait(2)
        gate.bind_servo(OWNER, pause)
        gate.claim(OWNER)
        with ThreadPoolExecutor(max_workers=1) as pool:
            first = pool.submit(gate.claim_explicit, 'first', 'move')
            try:
                self.assertTrue(released.wait(1))
                with self.assertRaisesRegex(ValueError, 'handover_pending'):
                    gate.claim(OWNER)
                with self.assertRaisesRegex(ValueError, 'handover_pending'):
                    gate.claim_explicit('second', 'move_to')
            finally:
                complete.set()
            first.result(timeout=1)
        self.assertEqual('first', gate.owner)

    def test_neither_pause_exception_nor_confirmation_without_release_transfers_control(self):
        for pause in (Mock(side_effect=TimeoutError()), Mock(return_value=True)):
            gate = MotionGate()
            gate.bind_servo(OWNER, pause)
            gate.claim(OWNER)
            with self.assertRaisesRegex(ValueError, 'stop_unconfirmed'):
                gate.claim_explicit('new', 'move')
            self.assertEqual(OWNER, gate.owner)
            gate.release(OWNER)
            gate.claim('other')
