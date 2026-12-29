"""Y1 stream -> explicit drive. Real card wiring, offline ROS and factory doubles."""
import json
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from cards import BaseDrivePlugin
from device import build_plugins
from external_ros import SnapshotBackend
from native_backend import NativeBackend
from spatial_backend import SpatialBackend
from test_navi_servo import command


class DriveWiringTests(unittest.TestCase):
    def test_drive_receives_the_configured_servo_at_construction(self):
        ros = SimpleNamespace(ctx_core=None,executor_core=Mock())
        for enabled in (True,False):
            cfg = {'plugins':{'base_drive':{'enabled':True},'base_servo':{'enabled':enabled}}}
            with patch('cards.BaseDrivePlugin',wraps=BaseDrivePlugin) as build:
                cards = build_plugins(cfg,'test',ros)
                self.assertIs(build.call_args.kwargs['servo'],cards[1] if enabled else None)
                self.assertIsInstance(cards[0],BaseDrivePlugin)
                if enabled:
                    self.assertIs(cards[0].gate,cards[1].gate)
                    for card in cards[:2]:
                        self.assertEqual(['base'],card.get_tool()['inputSchema']['x-resource'])


class _ReaderFixture(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        ros = SimpleNamespace(ctx_core=None,executor_core=Mock())
        cfg = {'plugins':{'base_drive':{'enabled':True},'base_servo':{'enabled':True}}}
        cards = build_plugins(cfg,'test',ros)
        self.drive,self.servo = cards[:2]
        self.gate = self.drive.gate
        self.calls, self.writes = [], []
        self.snapshots = SnapshotBackend(max_age_s=.2)
        self.post_brake_sample = False
        read_snapshot = self.snapshots.servo_snapshot
        def read_after_stop(after=None, **kwargs):
            # Provide the successful fixture's sample after the fake Stop
            # has returned. A timer can fire before the brake receipt.
            if self.post_brake_sample:
                self.assertIsNotNone(after)
                self.post_brake_sample = False
                self.sample()
            return read_snapshot(after, **kwargs)
        self.snapshots.servo_snapshot = read_after_stop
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
        self.modules = {'rclpy.node':SimpleNamespace(Node=Mock(return_value=self.node)),
                   'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),
                   'std_msgs.msg':SimpleNamespace(String=object())}
        with patch.dict(sys.modules,self.modules), patch('threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            out = self.servo.dispatch('start',dict(dry_run=False,confirm_motion=True))
        self.assertEqual('ready',out['state'],out)
        self.initial = self.servo.servo_id
        self.callback = self.node.create_subscription.call_args.args[2]
        time.sleep(.003)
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
                self.post_brake_sample = self.after_brake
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


class ReaderRestartTests(_ReaderFixture):
    def restart_reader(self):
        # The parent, its ownership gate and pending work survive the child.
        # The new child even has a fresh zero-speed sample and healthy status.
        self.snapshots = SnapshotBackend(max_age_s=.2)
        self.backend = NativeBackend(self.snapshots,Mock(),Mock(),odom_clock_error_bound_ms=0)
        self.backend.spatial.idle = Mock()
        self.backend.rpc.call.side_effect = self.firmware
        self.sample()

    def test_restarted_reader_rejects_old_admission_and_every_old_write(self):
        admission = next(p for method,p in self.calls if method=='chassis.servo_admit')
        write = dict(servo_id=self.initial,write_seq=1)
        self.restart_reader()
        for method,params in [('chassis.servo_admit',admission),
                              ('chassis.servo_admit',dict(admission,servo_id=time.monotonic_ns(),
                                  takeover_servo=True,handoff_from=self.initial,handoff_seq=0)),
                              ('chassis.cancel_pending',write),('chassis.status',write),
                              ('chassis.drive',write),('chassis.stop',write)]:
            with self.subTest(method=method), self.assertRaisesRegex(RuntimeError,'reader_session_lost'):
                self.backend.call(method,params)
        self.backend.rpc.call.assert_not_called()
        self.assertEqual((0,0),(self.backend._servo_id,self.backend._servo_seq))
        fresh = dict(admission,servo_id=time.monotonic_ns())
        self.assertTrue(self.backend.call('chassis.servo_admit',fresh)['admitted'])
        self.assertFalse(self.writes)

    def assert_stream_locked(self,reply):
        self.assertEqual('error',reply['state'])
        self.assertIn('reader_session_lost',reply['error'])
        self.assertIn('现场',reply['error'])
        count = len(self.calls)
        for action in ('stop','pause','resume','start'):
            again = self.servo.dispatch(action,dict(confirm_motion=True))
            self.assertIn('reader_session_lost',again['error'])
            self.assertFalse(again['terminal_confirmed'])
        self.assertIn('reader_session_lost',self.drive.dispatch('move',self.args)['error'])
        self.assertEqual(count,len(self.calls))
        info = self.servo.dispatch('info',{})
        self.assertFalse(info['stop_confirmed'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertEqual(self.initial,self.servo.servo_id)

    def test_restart_during_motion_locks_gate_and_does_not_retry_an_unowned_brake(self):
        self.callback(command(1))
        self.servo._tick()
        self.restart_reader()
        self.assert_stream_locked(self.servo.dispatch('stop',{}))
        self.assertEqual(['Drive'],self.writes)

    def test_pre_restart_pending_frame_cannot_reach_the_new_reader(self):
        self.callback(command(1))
        self.restart_reader()
        with patch.object(self.servo.event,'wait',side_effect=[False,True]):
            self.servo._run()
        self.assert_stream_locked(self.servo.dispatch('info',{}))
        self.assertFalse(self.writes)

    def test_concurrent_stop_cannot_reuse_a_lost_reader_session(self):
        def restart_during_drive(method, **params):
            if method == 'chassis.drive':
                self.servo.event.set()
                self.restart_reader()
            return self.call(method, **params)
        self.worker.call.side_effect = restart_during_drive
        self.callback(command(1))
        with patch.object(self.servo.event, 'wait', side_effect=[False, True]):
            self.servo._run()
        self.assert_stream_locked(self.servo.dispatch('info', {}))
        self.assertNotIn('chassis.stop', [method for method, _ in self.calls])
        self.assertFalse(self.writes)

    def test_plain_stationary_status_cannot_confirm_a_specific_stop(self):
        self.callback(command(1))
        self.servo._tick()
        self.worker.call.side_effect = lambda method,**p: (
            {'moving':False} if method=='chassis.status' else self.call(method,**p))
        report = self.servo.dispatch('stop',{})
        self.assertFalse(report['terminal_confirmed'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.worker.call.side_effect = self.call
        self.sample()
        self.assertTrue(self.servo.dispatch('stop',{})['terminal_confirmed'])
        self.assertEqual(['Drive','Stop'],self.writes)

    def test_restart_after_stop_before_status_cannot_confirm_old_session(self):
        self.callback(command(1))
        self.servo._tick()
        def restart_after_brake(method,**params):
            result=self.call(method,**params)
            if method=='chassis.stop':
                self.restart_reader()
            return result
        self.worker.call.side_effect = restart_after_brake
        self.assert_stream_locked(self.servo.dispatch('stop',{}))
        self.assertEqual(['Drive','Stop'],self.writes)

    def test_restart_before_handoff_cannot_transfer_a_stale_session(self):
        self.restart_reader()
        self.assert_stream_locked(self.drive.dispatch('move',self.args))
        self.assertFalse(self.writes)

    def test_restart_after_explicit_drive_preserves_the_action_and_unknown_stop(self):
        done = threading.Event()
        self.drive.notify.side_effect = lambda *a:done.set()
        def restart_after_drive(method,**params):
            result=self.call(method,**params)
            if method=='chassis.drive':
                self.restart_reader()
            return result
        self.worker.call.side_effect = restart_after_drive
        out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        self.assertTrue(done.wait(2))
        ident,status,payload,_=self.drive.notify.call_args.args
        self.assertEqual((out['action_id'],'error','unknown'),(ident,status,payload['physical_outcome']))
        self.assertIn('reader_session_lost',payload['error'])
        count = len(self.calls)
        for action in ('stop_move','info','stop_move'):
            report=self.drive.dispatch(action,{})
            self.assertIn('reader_session_lost',report['error'])
            self.assertEqual((ident,False,'unknown'),(report['action_id'],report['terminal_confirmed'],
                                                     report['physical_state']))
        self.assertEqual(count,len(self.calls))
        self.assertEqual(ident,self.gate.owner)
        self.assertEqual(['Drive'],self.writes)


class StopFeedbackTests(_ReaderFixture):
    def test_legacy_move_and_relative_wait_for_stationary_after_transient_motion(self):
        self.assertEqual('idle',self.servo.stop()['state'])
        for action,args in (('move',dict(vx=.03,duration=.1)),('move_relative',dict(x=0,y=0,yaw=0))):
            with self.subTest(action=action):
                checks=[]
                done=threading.Event()
                self.drive.notify.side_effect=lambda *a:done.set()
                def worker(method,**params):
                    if method=='chassis.status':
                        checks.append(self.gate.owner)
                        return {'moving':len(checks)<3}
                    if method=='chassis.odometry':
                        return self.call(method,**params)
                    return {'accepted':True}
                self.worker.call.side_effect=worker
                out=self.drive.dispatch(action,dict(args,confirm_motion=True))
                self.assertEqual('moving',out['state'],out)
                self.assertTrue(done.wait(2))
                self.assertEqual([out['action_id']]*3,checks)
                self.assertEqual((out['action_id'],'completed'),self.drive.notify.call_args.args[:2])
                self.assertIsNone(self.gate.owner)

    def test_new_motion_after_confirmed_servo_brake_requires_manual_recheck(self):
        checks=[]
        def after_brake(method,**params):
            result=self.call(method,**params)
            if method=='chassis.status' and params.get('servo_id'):
                checks.append(self.gate.owner)
                if len(checks)==2:
                    result['moving']=True
            return result
        self.worker.call.side_effect=after_brake
        done=threading.Event()
        self.drive.notify.side_effect=lambda *a:done.set()
        out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        self.assertTrue(done.wait(2))
        ident,status,payload,_=self.drive.notify.call_args.args
        self.assertEqual((out['action_id'],'error'),(ident,status))
        self.assertIn('base_stop_unconfirmed',payload['error'])
        self.assertEqual(ident,self.gate.owner)
        session, seq = self.drive._session, self.drive._write_seq
        receipt = self.drive.dispatch('stop_move',{})
        self.assertTrue(receipt['terminal_confirmed'])
        self.assertEqual((ident, session, seq, 'confirmed_stop', False),
                         tuple(receipt.get(key) for key in
                               ('action_id', 'servo_id', 'write_seq', 'stop_basis', 'not_driver_owned')))
        self.assertEqual(1,self.writes.count('Stop'))
        self.assertIsNone(self.gate.owner)

    def test_repeated_stop_preserves_no_write_receipt_and_checks_status_again(self):
        with patch('cards.threading.Thread'):
            move = self.drive.dispatch('move', self.args)
        self.assertEqual('moving', move['state'], move)
        first = self.drive.dispatch('stop_move', {})
        self.assertTrue(first['terminal_confirmed'])
        self.assertEqual('no_write', first['stop_basis'])
        first['measured']['vx'] = 1.  # A caller cannot mutate the recorded receipt.
        self.calls.clear()
        again = self.drive.dispatch('stop_move', {})
        self.assertEqual(['chassis.status'], [method for method, _ in self.calls])
        for key in ('action_id', 'stop_basis', 'servo_id', 'write_seq', 'not_driver_owned'):
            self.assertEqual(first[key], again.get(key), key)
        self.assertEqual(0., again['measured']['vx'])
        self.assertTrue(again['terminal_confirmed'])
        self.assertFalse(self.writes)


class FactoryIdleTests(_ReaderFixture):
    def setUp(self):
        super().setUp()
        self.backend.spatial=SpatialBackend(self.backend.rpc,self.backend.skills)
        self.backend.rpc.call.side_effect=self.factory
        self.workflow={'current_none':{}}
        self.navigation={'value':{'state':'NAVIGATION_STATE_IDLE'}}
        self.checks=[]

    def factory(self,board,service,method,*args,**kw):
        if method=='InFlightWorkflowStatus' or board=='navigator':
            self.checks.append((method,kw.get('timeout')))
            return self.workflow if method=='InFlightWorkflowStatus' else self.navigation
        return self.firmware(board,service,method,*args,**kw)

    def second_frame(self,reason,*,takeover=False):
        if takeover:
            # Dispatch through the real handoff, manually clock two iterations
            # of the explicit mover rather than racing its background thread.
            with patch('cards.threading.Thread.start',autospec=True):
                out=self.drive.dispatch('move',self.args)
            self.assertEqual('moving',out['state'],out)
            self.assertNotEqual(self.initial,self.drive._session)
            self.checks.clear()
            def write():
                self.drive._drive(*self.drive._active,dict(vx=.03,vy=0,wz=.06))
        else:
            self.callback(command(1))
            write=self.servo._tick
        with patch('native_backend.time.monotonic',return_value=time.monotonic()) as clock:
            write()
            self.assertEqual(['Drive'],self.writes)
            self.assertEqual(['InFlightWorkflowStatus','GetStatus'],[name for name,_ in self.checks])
            self.checks.clear()
            clock.return_value+=.06
            if reason=='workflow':
                self.workflow={'current':{'state':'WORKFLOW_STATE_RUNNING'}}
            elif reason=='navigator':
                self.navigation={'value':{'state':'NAVIGATION_STATE_NAVIGATING'}}
            elif reason=='unknown':
                self.navigation={}
            else:
                def slow(board,service,method,*a,**kw):
                    if method=='InFlightWorkflowStatus':
                        clock.return_value+=.082
                    return self.factory(board,service,method,*a,**kw)
                self.backend.rpc.call.side_effect=slow
            error={'workflow':'factory_workflow_busy','navigator':'factory_navigator_busy',
                   'unknown':'factory_navigator_busy','slow':'drive_expired'}[reason]
            try:
                write()
            except RuntimeError as exc:
                self.assertIn(error,str(exc))
            else:
                self.fail(f'expected {error} at 60 ms, checks={self.checks}, writes={self.writes}')
        self.assertEqual(['Drive'],self.writes)
        expected=['InFlightWorkflowStatus']
        if reason in ('navigator','unknown'):
            expected.append('GetStatus')
        self.assertEqual(expected,[name for name,_ in self.checks])
        self.assertTrue(all(0<timeout<=.1 for _,timeout in self.checks))

    def test_stream_rechecks_navigation_at_60_ms(self):
        self.second_frame('navigator')

    def test_takeover_rechecks_navigation_at_60_ms(self):
        self.second_frame('navigator',takeover=True)

    def test_takeover_minimum_watchdog_starts_on_delivery(self):
        drive = BaseDrivePlugin({'watchdog_ms': 20}, self.worker, self.gate, servo=self.servo)
        with patch('cards.threading.Thread.start', autospec=True):
            move = drive.dispatch('move', self.args)
        self.assertEqual('moving', move['state'], move)
        wall, start = time.time(), time.monotonic()
        with patch('time.time', return_value=wall), patch('time.monotonic', return_value=start) as clock:
            def delayed(board, service, method, *args, **kwargs):
                if method == 'GetBatteryStatus':
                    clock.return_value += .040
                return self.factory(board, service, method, *args, **kwargs)
            self.backend.rpc.call.side_effect = delayed
            timing = drive._drive(*drive._active, dict(vx=.03, vy=0, wz=0))
        sent, = [p for method, p in self.calls if method == 'chassis.drive']
        self.assertEqual(20, sent['watchdog_ms'])
        self.assertEqual((wall*1000+100, start*1000+100),
                         (sent['expires_wall_ms'], sent['expires_mono_ms']))
        self.assertEqual(40, timing['stages_ms']['battery'])
        self.assertEqual(['Drive'], self.writes)
        self.assertEqual(20_000_000, self.backend.rpc.call.call_args.args[3]['watchdog_timeout'])

    def test_ordinary_drive_keeps_configured_wall_deadline_without_a_servo_session(self):
        self.servo.stop()
        drive = BaseDrivePlugin({'watchdog_ms': 375}, self.worker, self.gate, servo=self.servo)
        with patch('cards.threading.Thread.start', autospec=True):
            move = drive.dispatch('move', dict(duration=.1, vx=.03, confirm_motion=True))
        self.assertEqual('moving', move['state'], move)
        with patch('time.time', return_value=123.45675):
            drive._drive(*drive._active, dict(vx=.03, vy=0, wz=0))
        sent, = [p for method, p in self.calls if method == 'chassis.drive']
        self.assertEqual(dict(vx=.03, vy=0, wz=0, watchdog_ms=375, expires_wall_ms=123831), sent)

    def test_second_frame_blocks_busy_workflow_before_navigation(self):
        self.second_frame('workflow')

    def test_second_frame_rejects_missing_navigation_state(self):
        self.second_frame('unknown',takeover=True)

    def test_second_frame_evaluates_idle_within_existing_deadline(self):
        self.second_frame('slow')

    def test_expiry_names_blocked_stage_and_last_completed_check_in_info(self):
        self.callback(command(1))
        with patch('native_backend.time.monotonic',return_value=time.monotonic()) as clock:
            def slow(board,service,method,*a,**kw):
                if method=='InFlightWorkflowStatus':
                    clock.return_value+=.082
                return self.factory(board,service,method,*a,**kw)
            self.backend.rpc.call.side_effect=slow
            with patch.object(self.servo.event,'wait',side_effect=[False,True]):
                self.servo._run()
        info=self.servo.dispatch('info',{})
        self.assertTrue(info['paused'])
        self.assertIn('drive_expired',info['error'])
        self.assertFalse(info['last_drive']['accepted'])
        self.assertEqual([],self.writes)
        timing=info['last_drive']['timing']
        self.assertEqual('navigation',timing['stage'])
        self.assertEqual(82,timing['stages_ms']['workflow'])
        self.assertEqual(82,timing['elapsed_ms'])
        self.assertEqual(18,timing['remaining_ms'])
        self.assertNotIn('drive',timing['stages_ms'])

    def test_success_exposes_actual_drive_time_separate_from_preflight(self):
        self.callback(command(1))
        with patch('native_backend.time.monotonic',return_value=time.monotonic()) as clock:
            def timed(board,service,method,*a,**kw):
                clock.return_value+=.005
                return self.factory(board,service,method,*a,**kw)
            self.backend.rpc.call.side_effect=timed
            self.servo._tick()
        self.assertEqual(['Drive'],self.writes)
        timing=self.servo.dispatch('info',{})['last_drive']['timing']
        self.assertEqual(30,timing['elapsed_ms'])
        self.assertEqual(70,timing['remaining_ms'])
        self.assertEqual(5,timing['stages_ms']['drive'])
        self.assertEqual(5,timing['stages_ms']['battery'])
        self.assertEqual(5,timing['stages_ms']['estop'])
        self.assertEqual(5,timing['stages_ms']['chassis'])
        self.assertEqual(5,timing['stages_ms']['navigation'])
        self.assertEqual(5,timing['stages_ms']['workflow'])
        self.assertIn('odometry',timing['stages_ms'])

    def test_battery_timeout_is_not_a_drive_receipt(self):
        # A bare TimeoutError is copied across the asyncio thread boundary.
        # Exercise the actual reader envelope, not only a synchronous double.
        from http.server import ThreadingHTTPServer
        from device import WorkerClient
        from rpc import AsyncRunner, make_handler
        runner=AsyncRunner()
        self.addCleanup(runner.close)
        server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(self.backend,runner))
        self.addCleanup(server.server_close)
        thread=threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.01},daemon=True)
        thread.start()
        self.addCleanup(thread.join,1)
        self.addCleanup(server.shutdown)
        self.servo.worker=WorkerClient(f'http://127.0.0.1:{server.server_port}',timeout_s=1.)
        def fault(board,service,method,*a,**kw):
            if method=='GetBatteryStatus':
                raise TimeoutError('battery_rpc_timeout')
            return self.factory(board,service,method,*a,**kw)
        self.backend.rpc.call.side_effect=fault
        self.callback(command(1))
        with patch.object(self.servo.event,'wait',side_effect=[False,True]):
            self.servo._run()
        info=self.servo.dispatch('info',{})
        self.assertIn('TimeoutError: battery_rpc_timeout',info['error'])
        self.assertTrue(info['paused'])
        self.assertIsNone(info['last_drive']['accepted'])
        self.assertEqual([],self.writes)
        self.assertEqual('battery',info['last_drive']['timing']['stage'])

    def test_takeover_exposes_pre_send_expiry_with_action_id(self):
        with patch('cards.threading.Thread.start',autospec=True):
            out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        with patch('native_backend.time.monotonic',return_value=time.monotonic()) as clock:
            def delayed(board,service,method,*a,**kw):
                if method=='GetBatteryStatus':
                    clock.return_value+=.085
                return self.factory(board,service,method,*a,**kw)
            self.backend.rpc.call.side_effect=delayed
            self.drive._move(*self.drive._active,.1,dict(vx=.03,vy=0,wz=0))
        self.assertEqual([],self.writes)
        ident,status,payload,_=self.drive.notify.call_args.args
        self.assertEqual((out['action_id'],'error'),(ident,status))
        timing=payload['drive_timing']
        self.assertEqual('drive',timing['stage'])
        self.assertEqual(85,timing['stages_ms']['battery'])
        self.assertEqual(15,timing['remaining_ms'])


class PreflightTests(_ReaderFixture):
    def cancel_in_preflight(self, *, valid_receipt=True):
        # Deliver the next zero frame through the actual subscription while
        # the real reader is waiting for a battery reply, before firmware Drive.
        def cancel(board,service,method,*a,**kw):
            if method == 'GetBatteryStatus':
                self.callback(command(2,x=0,w=0))
            return self.firmware(board,service,method,*a,**kw)
        self.backend.rpc.call.side_effect=cancel
        self.callback(command(1))
        with patch.object(self.servo.event,'wait',side_effect=[False,True]):
            self.servo._run()
        self.backend.rpc.call.side_effect=self.firmware
        self.assertTrue(self.servo.last_drive['cancelled'])
        expected = [('chassis.drive',1),('chassis.cancel_pending',1),('chassis.stop',2)]
        if valid_receipt:
            expected.append(('chassis.status',2))
        self.assertEqual(expected,[(method,p['write_seq']) for method,p in self.calls if 'write_seq' in p])
        self.assertEqual([],self.writes)

    def test_zero_before_first_send_then_takeover_without_braking_unowned_chassis(self):
        self.cancel_in_preflight()
        self.assertTrue(self.servo.stop_confirmed)
        receipt=self.servo.stop_receipt
        with patch('cards.threading.Thread.start',autospec=True) as launch:
            out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        self.assertEqual(1,launch.call_count)
        self.assertEqual('no_write',receipt['stop_basis'])
        self.assertEqual(2,receipt['write_seq'])
        self.assertGreater(self.servo.measured['stamp_ns'],receipt['measured']['stamp_ns'])
        self.assertEqual(out['action_id'],self.gate.owner)
        self.assertTrue(self.servo.paused)
        self.assertEqual([],self.writes)

    def test_unproven_no_write_needs_explicit_retry_and_fresh_stationary_feedback(self):
        def ambiguous(method,**p):
            out=self.call(method,**p)
            if method=='chassis.stop':
                out.pop('stop_basis',None)
            return out
        self.worker.call.side_effect=ambiguous
        self.cancel_in_preflight(valid_receipt=False)
        self.assertFalse(self.servo.stop_confirmed)
        self.assertIn('receipt_mismatch',self.servo.error)
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.worker.call.side_effect=self.call
        self.x=.1
        self.sample()
        self.assertFalse(self.servo.stop()['terminal_confirmed'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.x=0.
        self.sample()
        self.assertTrue(self.servo.stop()['terminal_confirmed'])
        self.assertEqual('no_write',self.servo.stop_receipt['stop_basis'])
        self.assertIsNone(self.gate.owner)
        self.assertEqual([],self.writes)

    def test_final_presend_check_restores_no_write_before_takeover(self):
        def cancel_before_invoke(board,service,method,*a,**kw):
            if method=='Drive':
                # FirmwareRpc rechecks this budget after preparing the request.
                self.callback(command(2,x=0,w=0))
                kw['budget']()
            return self.firmware(board,service,method,*a,**kw)
        self.backend.rpc.call.side_effect=cancel_before_invoke
        self.callback(command(1))
        self.servo._tick()
        self.assertTrue(self.servo.last_drive['cancelled'])
        with patch('cards.threading.Thread.start',autospec=True):
            out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        self.assertEqual('no_write',self.servo.stop_receipt['stop_basis'])
        self.assertEqual([],self.writes)

    def test_cancelled_drive_still_requires_new_handoff_sample(self):
        self.cancel_in_preflight()
        self.update=False
        out=self.drive.dispatch('move',self.args)
        self.assertEqual('error',out['state'])
        self.assertIn('odometry',out['error'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertEqual([],self.writes)

    def test_previous_confirmed_brake_survives_next_cancelled_preflight(self):
        self.callback(command(1))
        self.servo._tick()
        self.callback(command(2,x=0,w=0))
        self.servo._tick()
        self.assertEqual(['Drive','Stop'],self.writes)
        def cancel(board,service,method,*a,**kw):
            if method=='GetBatteryStatus':
                self.callback(command(4,x=0,w=0))
            return self.firmware(board,service,method,*a,**kw)
        self.backend.rpc.call.side_effect=cancel
        self.servo.last_submit=self.servo.last_apply=0
        self.callback(command(3))
        self.servo._tick()
        self.backend.rpc.call.side_effect=self.firmware
        self.assertTrue(self.servo.last_drive['cancelled'])
        with patch('cards.threading.Thread.start',autospec=True):
            out=self.drive.dispatch('move',self.args)
        self.assertEqual('moving',out['state'],out)
        self.assertEqual('confirmed_stop',self.servo.stop_receipt['stop_basis'])
        self.assertEqual(['Drive','Stop'],self.writes)

    def test_ambiguous_drive_timeout_still_requires_physical_brake(self):
        def timeout(board,service,method,*a,**kw):
            result=self.firmware(board,service,method,*a,**kw)
            if method=='Drive':
                raise TimeoutError('drive_reply_lost')
            return result
        self.backend.rpc.call.side_effect=timeout
        self.fail_brake=True
        self.callback(command(1))
        with patch.object(self.servo.event,'wait',side_effect=[False,True]):
            self.servo._run()
        self.assertFalse(self.servo.stop_confirmed)
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.assertEqual(['Drive','Stop'],self.writes)
        self.fail_brake=False
        self.assertTrue(self.servo.stop()['terminal_confirmed'])
        self.assertEqual(['Drive','Stop','Stop'],self.writes)
        self.assertEqual('confirmed_stop',self.servo.stop_receipt['stop_basis'])


class HandoffTests(_ReaderFixture):
    def setUp(self):
        super().setUp()
        self.callback(command(1))
        self.servo._tick()
        self.assertEqual(['Drive'],self.writes)

    def test_lost_post_stop_feedback_retry_never_repeats_stop_or_claims_no_write(self):
        self.after_brake=False
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        self.assertFalse(self.servo.stop_confirmed)
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.sample()
        self.assertTrue(self.servo.stop()['terminal_confirmed'])
        self.assertEqual('confirmed_stop',self.servo.stop_receipt['stop_basis'])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertIsNone(self.gate.owner)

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
        with patch('cards.threading.Thread.start',autospec=True) as launch:
            out=self.drive.dispatch('move_relative',args)
        self.assertEqual('moving',out['state'],out)
        self.assertEqual(1,launch.call_count)
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertEqual(('chassis.odometry',out['action_id']),owners[-1])
        self.assertTrue(all(owner is not None for _,owner in owners))
        self.assertEqual(out['action_id'],self.gate.owner)
        self.assertEqual('error',self.servo.dispatch('resume',{'confirm_motion':True})['state'])
        self.assertEqual(out['action_id'],self.gate.owner)

    def test_missing_initial_pose_after_transfer_releases_only_unused_claim(self):
        args=dict(x=.1,y=0,yaw=0,confirm_motion=True,takeover_servo=True)
        claims=[]
        def worker(method,**p):
            if method=='chassis.odometry' and not claims:
                claims.append((self.gate.owner,self.backend._servo_id))
                raise RuntimeError('relative_initial_pose_missing')
            result=self.call(method,**p)
            if method=='chassis.odometry' and self.writes.count('Drive')>=2:
                result['pose']['pose']['position']['x']=.1
            return result
        self.worker.call.side_effect=worker
        out=self.drive.dispatch('move_relative',args)
        self.assertEqual('relative_initial_pose_missing',out['error'])
        owner,unused=claims[0]
        self.assertTrue(owner.startswith('cruzr_move_'))
        self.assertGreater(unused,self.initial)
        self.assertEqual(0,self.backend._servo_seq)
        self.assertEqual(['Drive','Stop'],self.writes)
        self.drive.notify.assert_not_called()
        self.assertTrue(self.servo.paused)
        self.assertIsNone(self.gate.owner)
        self.assertIsNone(self.drive._pending)
        self.assertIsNone(self.drive._active)
        self.assertIsNone(self.drive._session)
        self.assertEqual('error',self.drive.dispatch('move_relative',args)['state'])
        self.assertEqual(['Drive','Stop'],self.writes)
        with patch.dict(sys.modules,self.modules),patch('threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            resumed=self.servo.dispatch('resume',dict(confirm_motion=True))
        self.assertEqual('ready',resumed['state'],resumed)
        self.assertGreater(self.servo.servo_id,unused)
        with self.assertRaisesRegex(RuntimeError,'stale_or_unadmitted'):
            self.backend.call('chassis.drive',dict(servo_id=unused,write_seq=1))
        self.assertEqual(['Drive','Stop'],self.writes)
        done=threading.Event()
        self.drive.notify.side_effect=lambda *a:done.set()
        retry=self.drive.dispatch('move_relative',args)
        self.assertEqual('moving',retry['state'],retry)
        self.assertNotEqual(owner,retry['action_id'])
        self.assertTrue(done.wait(2))
        self.assertEqual((retry['action_id'],'completed'),self.drive.notify.call_args.args[:2])
        self.assertEqual('Drive',self.writes[2])
        self.assertEqual('Stop',self.writes[-1])
        self.assertTrue(self.servo.paused)
        self.assertIsNone(self.gate.owner)

    def test_failed_brake_latches_and_does_not_auto_retry(self):
        self.fail_brake=True
        self.assertEqual('error',self.drive.dispatch('move',self.args)['state'])
        again=self.drive.dispatch('move',self.args)
        self.assertEqual('error',again['state'])
        self.assertIn('base_servo.stop',again['error'])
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

    def test_accepted_drive_cannot_be_reclassified_as_no_write(self):
        def contradictory(method,**p):
            out=self.call(method,**p)
            if method=='chassis.stop':
                out.update(stop_basis='no_write',not_driver_owned=True)
            return out
        self.worker.call.side_effect=contradictory
        self.assertFalse(self.servo.stop()['terminal_confirmed'])
        self.assertEqual('cruzr_servo',self.gate.owner)
        self.worker.call.side_effect=self.call
        self.assertTrue(self.servo.stop()['terminal_confirmed'])
        self.assertEqual(['Drive','Stop'],self.writes)

    def test_explicit_stop_cancels_new_session_preflight_without_firmware_write(self):
        entered,release,finished=threading.Event(),threading.Event(),threading.Event()
        def block(board,service,method,*a,**kw):
            if method=='GetBatteryStatus' and self.backend._servo_id != self.initial:
                entered.set()
                release.wait(1)
            return self.firmware(board,service,method,*a,**kw)
        def observe(method,**p):
            out=self.call(method,**p)
            if method=='chassis.cancel_pending':
                release.set()
            return out
        self.backend.rpc.call.side_effect=block
        self.worker.call.side_effect=observe
        self.drive.notify.side_effect=lambda *a:finished.set()
        with patch.object(self.servo,'cancel_write',wraps=self.servo.cancel_write) as cancel:
            out=self.drive.dispatch('move',self.args)
            self.assertEqual('moving',out['state'],out)
            try:
                self.assertTrue(entered.wait(1))
                token=self.drive._session
                self.drive.dispatch('stop_move',{})
                cancel.assert_called_once_with(token,1)
            finally:
                release.set()
                finished.wait(2)
        self.assertEqual((out['action_id'],'cancelled'),self.drive.notify.call_args.args[:2])
        self.assertEqual(['Drive','Stop'],self.writes)
        self.assertIsNone(self.gate.owner)

    def test_explicit_move_does_not_release_on_missing_stop_basis(self):
        def ambiguous(method,**p):
            out=self.call(method,**p)
            if method=='chassis.stop' and p['servo_id']!=self.initial:
                out.pop('stop_basis',None)
            return out
        self.worker.call.side_effect=ambiguous
        finished=threading.Event()
        self.drive.notify.side_effect=lambda *a:finished.set()
        out=self.drive.dispatch('move',self.args)
        self.assertTrue(finished.wait(2))
        self.assertEqual((out['action_id'],'error'),self.drive.notify.call_args.args[:2])
        self.assertEqual(out['action_id'],self.gate.owner)
        self.worker.call.side_effect=self.call
        self.assertTrue(self.drive.dispatch('stop_move',{})['terminal_confirmed'])
        self.assertEqual(2,self.writes.count('Stop'))
        self.assertIsNone(self.gate.owner)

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
        self.assertEqual((before,1),(self.servo.rejected,self.servo.dropped))
        self.servo._submit(raw,time.monotonic())
        self.assertEqual((before,2),(self.servo.rejected,self.servo.dropped))
        self.assertEqual('non_increasing_seq',self.servo.last['reason'])
        self.callback(command(2))
        self.servo._submit(json.loads(command(3).data),time.monotonic())
        self.servo.last_submit=0
        self.servo._tick()
        self.assertEqual((before,3),(self.servo.rejected,self.servo.dropped))
        self.assertEqual(2,self.servo.last['seq'])
