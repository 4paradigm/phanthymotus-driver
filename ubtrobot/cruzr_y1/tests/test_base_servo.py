"""Navi contract, clock/TTL, ownership and braking without hardware motion."""
import threading
import time
import sys
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace as Obj
from base_servo import BaseServoPlugin,descriptor,ZERO
from cards import MotionGate
from common.control import parse_descriptor
from native_backend import NativeBackend
from device import WorkerClient
from test_navi_servo import accepted_motion


class ServoTests(unittest.TestCase):
    def ros(self,node):
        return patch.dict(sys.modules,{'rclpy.node':Obj(Node=Mock(return_value=node)),
            'rclpy.qos':Obj(qos_profile_sensor_data=object()),'std_msgs.msg':Obj(String=object())})

    def test_real_start_requires_once_per_start_confirmation_before_subscription(self):
        for args in ({'dry_run':False},{'dry_run':False,'confirm_motion':False}):
            worker,node,gate=Mock(),Mock(),MotionGate()
            c=BaseServoPlugin({}, {}, 'test',Obj(ctx_core=object(),executor_core=Mock()),worker,gate)
            with self.ros(node),patch('base_servo.threading.Thread'):
                out=c.dispatch('start',args)
            self.assertEqual('error',out['state']);self.assertIn('confirm_motion',out['error'])
            worker.call.assert_not_called();node.create_subscription.assert_not_called()
            self.assertIsNone(gate.owner)

    def test_vendor_admission_denied_or_unavailable_never_creates_subscription(self):
        for reply in ({'admitted':False},{},TimeoutError('unavailable')):
            worker,node,gate=Mock(),Mock(),MotionGate()
            if isinstance(reply,Exception):worker.call.side_effect=reply
            else:worker.call.return_value=reply
            c=BaseServoPlugin({}, {}, 'test',Obj(ctx_core=object(),executor_core=Mock()),worker,gate)
            with self.ros(node),patch('base_servo.threading.Thread'):
                out=c.dispatch('start',{'dry_run':False,'confirm_motion':True})
            self.assertEqual('error',out['state']);node.create_subscription.assert_not_called()
            self.assertIsNone(gate.owner)
            self.assertEqual(['chassis.servo_admit'],[x.args[0] for x in worker.call.call_args_list])

    def test_admission_precedes_subscription_and_dry_run_skips_it(self):
        for dry in (False,True):
            worker,node,gate=Mock(),Mock(),MotionGate();events=[]
            worker.call.side_effect=lambda *a,**k: events.append('admit') or {'admitted':True,'servo_id':k['servo_id']}
            node.create_subscription.side_effect=lambda *a,**k: events.append('subscribe') or Mock()
            c=BaseServoPlugin({}, {}, 'test',Obj(ctx_core=object(),executor_core=Mock()),worker,gate)
            with self.ros(node),patch('base_servo.threading.Thread'):
                self.assertEqual('ready',c.dispatch('start',{'dry_run':dry,'confirm_motion':True})['state'])
            self.assertEqual(['subscribe'] if dry else ['admit','subscribe'],events)

    def test_real_resume_requires_new_confirmation_after_resource_release(self):
        c,w,g=self.card();c.paused=True;c.owner=None;g.release('cruzr_servo')
        self.assertEqual('error',c.dispatch('resume',{})['state'])
        self.assertTrue(c.paused);self.assertIsNone(g.owner);w.call.assert_not_called()

    def test_control_transport_does_not_inherit_fifty_second_timeout(self):
        slow=WorkerClient('http://127.0.0.1:18748',50)
        c=BaseServoPlugin({}, {},'test',None,slow,MotionGate())
        self.assertEqual(1.,c.worker.timeout_s)
        self.assertEqual(50.,slow.timeout_s)

    def test_blocked_watchdog_rpc_does_not_hold_control_lock_or_block_lifecycle(self):
        for action in ('stop','pause'):
            with self.subTest(action=action):
                c,w,g=self.card();c.hardware_active=True;c.deadline=time.monotonic()*1000-1
                entered,release=threading.Event(),threading.Event()
                def call(method,**kwargs):
                    if method=='chassis.stop':entered.set();release.wait(2)
                    return accepted_motion(method,**kwargs)
                w.call.side_effect=call
                t=threading.Thread(target=c._tick);t.start()
                try:
                    self.assertTrue(entered.wait(1))
                    before=time.monotonic();out=c.dispatch(action,{})
                    self.assertLess(time.monotonic()-before,.5)
                    self.assertEqual('error',out['state']);self.assertTrue(c.paused)
                    self.assertEqual('cruzr_servo',g.owner)
                    self.assertIsNotNone(c.dispatch('info',{}))
                    self.assertEqual('error',c.dispatch('config',{'dry_run':True})['state'])
                finally:release.set();t.join(1)
                self.assertFalse(t.is_alive())
                self.assertEqual('idle',c.dispatch('stop',{})['state']);self.assertIsNone(g.owner)

    def test_blocked_drive_cannot_overtake_stop_or_send_a_second_command(self):
        c,w,g=self.card();c.inbox=(self.command(),time.monotonic())
        entered,release=threading.Event(),threading.Event();calls=[]
        def call(method,**kwargs):
            calls.append(method)
            if method=='chassis.drive':entered.set();release.wait(2)
            return accepted_motion(method,**kwargs)
        w.call.side_effect=call
        t=threading.Thread(target=c._tick);t.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertEqual('error',c.dispatch('stop',{})['state'])
            self.assertFalse(c.running);self.assertEqual('cruzr_servo',g.owner)
        finally:release.set();t.join(1)
        self.assertFalse(t.is_alive())
        self.assertTrue(c.stop_confirmed)
        self.assertEqual(['chassis.drive','chassis.stop','chassis.status'],calls)
        self.assertEqual('idle',c.dispatch('stop',{})['state'])
        c._tick()
        self.assertEqual(['chassis.drive','chassis.stop','chassis.status'],calls)

    def test_halt_during_drive_issues_one_brake_without_second_request(self):
        for action, fail in (('stop',False),('pause',False),('stop',True)):
            with self.subTest(action=action, fail=fail):
                c,w,g=self.card()
                c.inbox=(self.command(),time.monotonic())
                entered,release=threading.Event(),threading.Event()
                calls=[]
                def call(method,**args):
                    calls.append((method,args.get('write_seq')))
                    if method=='chassis.drive':
                        entered.set()
                        release.wait(3)
                    if method=='chassis.stop' and fail:
                        raise TimeoutError('brake_failed')
                    return accepted_motion(method,**args)
                w.call.side_effect=call
                thread=c.thread=threading.Thread(target=c._run)
                thread.start()
                try:
                    self.assertTrue(entered.wait(1))
                    response=c.dispatch(action,{})
                    self.assertIn('io_busy',response['error'])
                    self.assertFalse(response['terminal_confirmed'])
                    self.assertEqual('cruzr_servo',g.owner)
                finally:
                    release.set()
                    thread.join(1)
                self.assertFalse(thread.is_alive())
                expected=[('chassis.drive',1),('chassis.stop',2)]
                if not fail:
                    expected.append(('chassis.status',None))
                self.assertEqual(expected,calls)
                self.assertEqual(not fail,c.stop_confirmed)
                self.assertEqual(fail,c.hardware_active)
                self.assertEqual('cruzr_servo',g.owner)
                c._tick()
                self.assertEqual(expected,calls)
                if fail:
                    self.assertIn('brake_failed',c.dispatch('info',{})['error'])
                    self.assertEqual('error',c.dispatch('pause',{})['state'])
                    self.assertEqual(expected,calls)
                    fail=False
                    expected.extend([('chassis.stop',3),('chassis.status',None)])
                self.assertEqual('idle',c.dispatch('stop',{})['state'])
                self.assertEqual(expected,calls)
                self.assertIsNone(g.owner)

    def test_waiting_halt_does_not_retry_failed_brake_after_drive(self):
        c,w,g=self.card()
        c.inbox=(self.command(),time.monotonic())
        entered=threading.Event()
        calls=[]
        def call(method,**args):
            calls.append(method)
            if method=='chassis.drive':
                entered.set()
                c.event.wait(1)
                return {'accepted':True}
            raise TimeoutError('failed_first_brake')
        w.call.side_effect=call
        thread=c.thread=threading.Thread(target=c._run)
        thread.start()
        self.assertTrue(entered.wait(1))
        self.assertEqual('error',c.dispatch('stop',{})['state'])
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(['chassis.drive','chassis.stop'],calls)
        self.assertEqual('cruzr_servo',g.owner)
        self.assertFalse(c.stop_confirmed)

    def test_native_admission_fails_closed_without_chassis_health_or_mode(self):
        good={'mode':'CHASSIS_MODE_AUTONOMOUS','moving':False,'estop':False,'fault':False}
        for changes in ({'mode':'CHASSIS_MODE_FREE_DRIVE'},{'mode':'unknown'}, {'moving':True},
                        {'estop':True},{'fault':True},{'fault':None}):
            rpc=Mock();b=NativeBackend(Mock(),rpc,Mock());b.spatial.idle=Mock()
            rpc.call.return_value={'current':{**good,**changes}}
            with self.subTest(changes=changes),self.assertRaises(RuntimeError):
                b.call('chassis.servo_admit',{'confirm_motion':True})
            self.assertFalse(any(x.args[2]=='Drive' for x in rpc.call.call_args_list))
        rpc.call.return_value={'current':good}
        self.assertTrue(b.call('chassis.servo_admit',{'confirm_motion':True})['admitted'])
        rpc.reset_mock()
        with self.assertRaises(ValueError):b.call('chassis.servo_admit',{})
        rpc.call.assert_not_called()

    def card(self,dry=False):
        worker=Mock();worker.call.side_effect=accepted_motion
        gate=MotionGate();card=BaseServoPlugin({'dry_run':dry},{},'test',None,worker,gate)
        card.inbox_lock=threading.Lock();card.inbox=None
        card.running=True;card.paused=False
        if not dry:gate.claim('cruzr_servo');card.owner='cruzr_servo';card.servo_id=1
        with patch('time.time',return_value=time.time()-.002):
            card._new_sink()
        return card,worker,gate

    def command(self,**updates):
        now=time.time()*1000
        return {'schema':'motus.control/1','mode':'twist','dof':6,'source':'mcp__actucore__navi','priority':50,
                'seq':1,'values':[.05,0,0,0,0,.1],'stamp_ms':now,'obs_stamp_ms':now,'ttl_ms':200,**updates}

    def test_declares_navi_twist_body_si_limits(self):
        raw=descriptor({},{});parsed=parse_descriptor(raw)
        self.assertEqual(6,parsed.dof)
        self.assertEqual('base_link',raw['frame'])
        self.assertEqual(300,raw['rate']['watchdog_ms'])
        c,_,_=self.card(True)
        self.assertEqual('base_servo',c.get_tool()['name'])
        self.assertEqual('control/velocity',c.get_tool()['topic_in'][0]['format'])

    def test_ttl_stop_and_resume_barrier_reject_old_commands(self):
        c,w,g=self.card();c.inbox=(self.command(),time.monotonic());c._tick()
        self.assertEqual('chassis.drive',w.call.call_args.args[0])
        self.assertGreater(w.call.call_args.kwargs['expires_wall_ms'],time.time()*1000)
        c.deadline=time.monotonic()*1000-1;c._tick()
        self.assertEqual(ZERO,c.output)
        self.assertTrue(c.stop_confirmed)
        old=self.command(seq=2)
        # A packet from before activation is rejected even in the same millisecond.
        c._new_sink();c.inbox=(old,time.monotonic());c._tick()
        self.assertEqual('rejected',c.last['verdict'])
        self.assertEqual(ZERO,c.output)

    def test_stale_future_missing_observation_and_wrong_axes_never_drive(self):
        for changes in ({'obs_stamp_ms':time.time()*1000-1000},{'stamp_ms':time.time()*1000+5000},
                        {'obs_stamp_ms':None},{'ttl_ms':1000},{'values':[0,0,1,0,0,0]}):
            c,w,_=self.card();c.inbox=(self.command(**changes),time.monotonic());c._tick()
            self.assertFalse(any(x.args[0]=='chassis.drive' for x in w.call.call_args_list))

    def test_dry_run_does_not_claim_or_send_hardware_rpc(self):
        c,w,g=self.card(True);c.inbox=(self.command(),time.monotonic());c._tick();c._halt(True)
        self.assertIsNone(g.owner);w.call.assert_not_called()
        self.assertEqual(1,c.applied)

    def test_stop_failure_retains_base_ownership_for_retry(self):
        c,w,g=self.card();c.hardware_active=True;w.call.side_effect=RuntimeError('offline')
        self.assertEqual('error',c.dispatch('stop',{})['state'])
        self.assertEqual('cruzr_servo',g.owner)
        w.call.side_effect=accepted_motion
        self.assertEqual('idle',c.dispatch('stop',{})['state'])
        self.assertIsNone(g.owner)

    def test_resume_cannot_brake_another_card_on_failed_claim(self):
        c,w,g=self.card(True);c.dry_run=False;c.paused=True
        g.claim('other-navigation');w.reset_mock()
        self.assertEqual('error',c.dispatch('resume',{})['state'])
        self.assertIsNone(c.owner);w.call.assert_not_called()
        self.assertEqual('other-navigation',g.owner)

    def test_expired_command_is_not_sent_after_slow_factory_idle_check(self):
        rpc=Mock();b=NativeBackend(Mock(),rpc,Mock());b.spatial.idle=Mock()
        out=b.call('chassis.drive',{'vx':.1,'vy':0,'wz':0,'watchdog_ms':100,'expires_wall_ms':time.time()*1000-1})
        self.assertTrue(out['expired'])
        self.assertFalse(any(c.args[2]=='Drive' for c in rpc.call.call_args_list))

    def test_new_session_clears_commands_queued_while_paused(self):
        c,_,_=self.card(True)
        c.inbox=(self.command(stamp_ms=time.time()*1000+40),time.monotonic())
        c._new_sink()
        self.assertIsNone(c.inbox)

    def test_high_rate_input_is_checked_at_declared_expected_rate(self):
        c,w,_=self.card()
        c.inbox=(self.command(),time.monotonic());c._tick()
        applied=c.applied
        c.inbox=(self.command(seq=2),time.monotonic());c._tick()
        self.assertEqual(applied,c.applied)
        self.assertIsNotNone(c.inbox)

    def test_idle_servo_start_stop_never_brakes_another_factory_operation(self):
        c,w,g=self.card()
        self.assertEqual('idle',c.dispatch('stop',{})['state'])
        w.call.assert_not_called();self.assertIsNone(g.owner)

    def test_factory_navigation_refusal_does_not_brake_operator_on_cleanup(self):
        rpc=Mock();b=NativeBackend(Mock(),rpc,Mock())
        b.spatial.idle=Mock(side_effect=RuntimeError('factory_navigator_busy'))
        with self.assertRaises(RuntimeError):
            b.call('chassis.drive',{'vx':.1,'vy':0,'wz':0,'watchdog_ms':100})
        out=b.call('chassis.stop',{'if_driver_owned':True})
        self.assertTrue(out['not_driver_owned'])
        rpc.call.assert_not_called()
