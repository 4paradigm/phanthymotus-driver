"""Navi contract, clock/TTL, ownership and braking without hardware motion."""
import threading
import time
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace as Obj
from base_servo import BaseServoPlugin,descriptor,ZERO
from cards import MotionGate
from common.control import parse_descriptor
from native_backend import NativeBackend


class ServoTests(unittest.TestCase):
    def card(self,dry=False):
        worker=Mock();worker.call.return_value={'moving':False}
        gate=MotionGate();card=BaseServoPlugin({'dry_run':dry},{},'test',None,worker,gate)
        card.inbox_lock=threading.Lock();card.inbox=None
        card.running=True;card.paused=False
        if not dry:gate.claim('cruzr_servo');card.owner='cruzr_servo'
        card._new_sink()
        return card,worker,gate

    def command(self,**updates):
        now=time.time()*1000
        return {'schema':'motus.control/1','mode':'twist','dof':6,'source':'navi','priority':50,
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
        old=self.command(seq=2);c._new_sink();c.inbox=(old,time.monotonic());c._tick()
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
        w.call.side_effect=None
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
