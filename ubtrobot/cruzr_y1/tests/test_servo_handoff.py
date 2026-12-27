"""Y1 stream -> explicit drive. Real card wiring, offline ROS and factory doubles."""
import json
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from device import build_plugins
from external_ros import SnapshotBackend
from native_backend import NativeBackend
from test_navi_servo import command


class HandoffTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        ros = SimpleNamespace(ctx_core=None,executor_core=Mock())
        cfg = {'plugins':{'base_drive':{'enabled':True},'base_servo':{'enabled':True}}}
        cards = build_plugins(cfg,'test',ros)
        self.drive,self.servo = cards[:2]
        self.gate = self.drive.gate
        self.calls, self.writes = [], []
        self.snapshots = SnapshotBackend(max_age_s=.2)
        self.backend = NativeBackend(self.snapshots,Mock(),Mock(),odom_clock_error_bound_ms=0)
        self.backend.spatial.idle = Mock()
        self.backend.rpc.call.side_effect = self.firmware
        self.worker = Mock()
        self.worker.call.side_effect = self.call
        self.drive._worker = self.servo.worker = self.worker
        self.servo.cancel_worker = self.worker
        self.drive.notify = Mock()
        self.after_brake = self.update = True
        self.fail_brake = self.tamper = False
        self.x = 0.
        self.sample()
        modules = {'rclpy.node':SimpleNamespace(Node=Mock(return_value=self.node)),
                   'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),
                   'std_msgs.msg':SimpleNamespace(String=object())}
        with patch.dict(sys.modules,modules), patch('threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            out = self.servo.dispatch('start',dict(dry_run=False,confirm_motion=True))
        self.assertEqual('ready',out['state'],out)
        self.initial = self.servo.servo_id
        self.callback = self.node.create_subscription.call_args.args[2]
        time.sleep(.003)
        self.callback(command(1))
        self.servo._tick()
        self.assertEqual(['Drive'],self.writes)
        self.args = dict(vx=.05,duration=.1,confirm_motion=True,takeover_servo=True)

    def sample(self):
        sec,nsec = divmod(time.time_ns(),10**9)
        self.snapshots.receive('odom',dict(header=dict(stamp=dict(sec=sec,nanosec=nsec)),
            child_frame_id='base_link',twist=dict(twist=dict(linear=dict(x=self.x,y=0.),angular=dict(z=0.)))))

    def firmware(self,board,service,method,*args,**kwargs):
        if method in ('Drive','Stop'):
            self.writes.append(method)
            if method == 'Stop':
                if self.fail_brake:
                    raise TimeoutError('brake_unconfirmed')
                if self.after_brake:
                    threading.Timer(.01,self.sample).start()
            return {}
        if self.update and method == 'GetBatteryStatus':
            self.sample()
        return {'ObserveStatus':{'current':dict(mode='CHASSIS_MODE_AUTONOMOUS',moving=False,
                                                estop=False,fault=False)},
                'GetStatus':{'value':dict(is_active=False)},
                'GetBatteryStatus':{'value':dict(level=80,charging=False)}}[method]

    def call(self,method,**params):
        self.calls.append((method,params))
        if method=='chassis.odometry':
            return {'header':{'frame_id':'odom'},'pose':{'pose':{'position':{'x':0,'y':0},
                    'orientation':{'x':0,'y':0,'z':0,'w':1}}}}
        result = self.backend.call(method,params)
        if self.tamper and method=='chassis.servo_admit':
            result.pop('measured',None)
        return result

    def test_unconfirmed_invalid_and_passive_actions_never_take_over(self):
        for edit in ({'confirm_motion':1},{'takeover_servo':False},{'takeover_servo':'true'},
                     {'takeover_servo':1},{'duration':0},{'vx':10}):
            out = self.drive.dispatch('move',dict(self.args,**edit))
            self.assertEqual('error',out['state'])
        self.assertEqual('error',self.drive.dispatch('move',dict(duration=.1,confirm_motion=True))['state'])
        self.assertEqual('idle',self.drive.dispatch('stop_move',{})['state'])
        self.assertFalse(self.servo.paused)
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertEqual(['Drive'],self.writes)

    def test_explicit_move_pauses_brakes_transfers_and_never_resumes(self):
        result = self.drive.dispatch('move',self.args)
        self.assertEqual('moving',result['state'],result)
        until = time.monotonic()+2
        while not self.drive.notify.called and time.monotonic()<until:
            time.sleep(.01)
        self.assertEqual('completed',self.drive.notify.call_args.args[1])
        self.assertEqual(result['action_id'],self.drive.notify.call_args.args[0])
        self.assertEqual(['Drive','Stop','Drive'],self.writes[:3])
        self.assertEqual('Stop',self.writes[-1])
        new_writes=[params for method,params in self.calls if method=='chassis.drive'][1:]
        self.assertTrue(all(p['servo_id']>self.initial for p in new_writes))
        self.assertEqual('paused',self.servo.dispatch('info',{})['state'])
        self.assertIsNone(self.gate.owner)
        self.callback(command(99))
        self.servo._tick()
        self.assertEqual('Stop',self.writes[-1])

    def test_relative_pose_is_sampled_after_brake_and_claim_without_gap(self):
        owners = []
        def worker(method,**params):
            owners.append((method,self.gate.owner))
            return self.call(method,**params)
        self.worker.call.side_effect = worker
        args = dict(x=.1,y=0,yaw=0,confirm_motion=True,takeover_servo=True)
        # The executor is mocked, so provide the next measured sample inline.
        with patch('cards.threading.Thread.start',autospec=True) as launch:
            self.after_brake = False
            original = self.snapshots.servo_snapshot
            def refreshed(after=None):
                if after is not None:
                    self.sample()
                return original(after)
            self.snapshots.servo_snapshot = refreshed
            out=self.drive.dispatch('move_relative',args)
        self.assertEqual('moving',out['state'],out)
        self.assertEqual(1,launch.call_count)
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual(('chassis.odometry',out['action_id']),owners[-1])
        self.assertTrue(all(owner is not None for _,owner in owners))
        self.assertEqual(out['action_id'],self.gate.owner)
        self.assertEqual('error',self.servo.dispatch('resume',{'confirm_motion':True})['state'])
        self.assertEqual(out['action_id'],self.gate.owner)

    def test_failed_brake_latches_and_does_not_auto_retry(self):
        self.fail_brake=True
        for _ in range(2):
            self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertTrue(self.servo.paused)
        self.assertIsNone(self.drive._active)

    def test_missing_post_brake_odom_blocks_takeover(self):
        self.after_brake=False
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertFalse(self.servo.stop_confirmed)

    def test_admission_requires_a_new_sample_and_verified_reply(self):
        self.update=False
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertTrue(self.servo.paused)
        self.assertEqual('cruzr_servo',self.gate.owner)

    def test_unverified_feedback_at_admission_does_not_release(self):
        self.tamper=True
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertTrue(self.servo.paused)
        self.assertEqual('cruzr_servo',self.gate.owner)

    def test_stale_brake_receipt_does_not_authorize_next_session(self):
        def wrong_id(method,**params):
            result=self.call(method,**params)
            if method=='chassis.stop':
                result['servo_id']=self.initial-1
            return result
        self.worker.call.side_effect=wrong_id
        self.assertIn('receipt_mismatch',self.drive.dispatch('move',self.args)['error'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertTrue(self.servo.paused)
        self.assertFalse(self.servo.stop_confirmed)

    def test_released_or_unowned_stop_cannot_replace_firmware_receipt(self):
        def wrong_owner(method,**params):
            result=self.call(method,**params)
            if method=='chassis.stop':
                result['not_driver_owned']=True
            return result
        self.worker.call.side_effect=wrong_owner
        self.assertIn('receipt_mismatch',self.drive.dispatch('move',self.args)['error'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertFalse(self.servo.stop_confirmed)
        self.assertEqual('cruzr_servo',self.gate.owner)

    def test_estop_on_first_explicit_drive_blocks_output_and_keeps_servo_paused(self):
        def emergency(board,service,method,*args,**kwargs):
            if method=='GetStatus' and self.backend._servo_id != self.initial:
                return {'value':{'is_active':True}}
            return self.firmware(board,service,method,*args,**kwargs)
        self.backend.rpc.call.side_effect=emergency
        out = self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        until=time.monotonic()+2
        while not self.drive.notify.called and time.monotonic()<until:
            time.sleep(.01)
        ident,status,payload,_=self.drive.notify.call_args.args
        self.assertEqual((out['action_id'],'error'),(ident,status))
        self.assertIn('estop',payload['error'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual(ident,self.gate.owner)
        self.assertTrue(self.servo.paused)
        self.assertTrue(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertIsNone(self.gate.owner)

    def test_failed_brake_on_explicit_move_requires_operator_retry(self):
        def fail_second_stop(board,service,method,*args,**kwargs):
            if method=='Stop' and self.backend._servo_id != self.initial:
                self.fail_brake=True
            return self.firmware(board,service,method,*args,**kwargs)
        self.backend.rpc.call.side_effect=fail_second_stop
        out = self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        until=time.monotonic()+2
        while not self.drive.notify.called and time.monotonic()<until:
            time.sleep(.01)
        self.assertEqual('error',self.drive.notify.call_args.args[1])
        self.assertEqual(2,self.writes.count('Stop'))
        self.assertEqual(out['action_id'],self.gate.owner)
        token = self.drive._session
        self.assertIsNotNone(token)
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual('error',self.drive.dispatch('move',dict(duration=.1,confirm_motion=True))['state'])
        self.assertEqual(token,self.drive._session)
        self.assertEqual(out['action_id'],self.gate.owner)
        self.fail_brake=False
        self.backend.rpc.call.side_effect=self.firmware
        self.assertTrue(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertEqual(3,self.writes.count('Stop'))
        self.assertIsNone(self.gate.owner)
        self.assertTrue(self.servo.paused)

    def test_stop_stream_during_blocked_readmission_prevents_grant(self):
        entered,release = threading.Event(),threading.Event()
        def blocked(method,**params):
            if method=='chassis.servo_admit':
                entered.set()
                release.wait(2)
            return self.call(method,**params)
        self.worker.call.side_effect=blocked
        results=[]
        t=threading.Thread(target=lambda:results.append(self.drive.dispatch('move',self.args)))
        t.start()
        try:
            self.assertTrue(entered.wait(.5))
            start=time.monotonic()
            self.assertFalse(self.servo.dispatch('stop',{})['terminal_confirmed'])
            self.assertEqual('error',self.servo.dispatch('resume',{'confirm_motion':True})['state'])
            self.assertLess(time.monotonic()-start,.3)
        finally:
            release.set()
            t.join(2)
        self.assertFalse(t.is_alive())
        self.assertEqual('error',results[0]['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertTrue(self.servo.paused)
        self.assertEqual('cruzr_servo',self.gate.owner)

    def test_prior_brake_cannot_hide_later_unknown_or_moving_feedback(self):
        checks=[]
        fault=[True]
        def status_failure(method,**params):
            if method=='chassis.status' and self.backend._servo_id != self.initial:
                checks.append(method)
                if len(checks)>1 and fault[0]:
                    raise TimeoutError('status_no_longer_available')
            return self.call(method,**params)
        self.worker.call.side_effect=status_failure
        out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        until=time.monotonic()+2
        while not self.drive.notify.called and time.monotonic()<until:
            time.sleep(.01)
        self.assertEqual('error',self.drive.notify.call_args.args[1])
        self.assertFalse(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertEqual(out['action_id'],self.gate.owner)
        fault[0]=False
        self.x=.1
        self.sample()
        self.assertFalse(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertEqual(out['action_id'],self.gate.owner)
        self.x=0.
        self.sample()
        self.assertTrue(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertEqual(2,self.writes.count('Stop'))
        self.assertIsNone(self.gate.owner)

    def test_cancel_blocked_takeover_and_reject_concurrent_move(self):
        entered,release = threading.Event(),threading.Event()
        def blocked(method,**params):
            if method=='chassis.stop':
                entered.set()
                release.wait(2)
            return self.call(method,**params)
        self.worker.call.side_effect=blocked
        results=[]
        t=threading.Thread(target=lambda:results.append(self.drive.dispatch('move',self.args)))
        t.start()
        try:
            self.assertTrue(entered.wait(.5))
            start=time.monotonic()
            self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
            self.assertFalse(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
            self.assertLess(time.monotonic()-start,.3)
            self.assertEqual('cruzr_servo',self.gate.owner)
        finally:
            release.set()
            t.join(2)
        self.assertFalse(t.is_alive())
        self.assertEqual('error',results[0]['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertTrue(self.servo.paused)

    def test_pure_screening_and_single_replay_count_on_both_paths(self):
        raw=json.loads(command(1).data)
        before=self.servo.rejected
        previous=self.servo.last
        self.assertIsNone(self.servo._check_input(raw))
        self.assertEqual(before,self.servo.rejected)
        self.assertIs(previous,self.servo.last)
        self.callback(command(1))
        self.assertEqual(before+1,self.servo.rejected)
        self.servo._submit(raw,time.monotonic())
        self.assertEqual(before+2,self.servo.rejected)
        self.assertEqual('non_increasing_seq',self.servo.last['reason'])
        self.callback(command(2))
        self.servo._submit(json.loads(command(3).data),time.monotonic())
        self.servo.last_submit=0
        self.servo._tick()
        self.assertEqual(before+3,self.servo.rejected)
        self.assertEqual(2,self.servo.last['seq'])
