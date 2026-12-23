import math
import time
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch

from agilex.piper.trajectory import card, executor, servo_adapter
from .test_card import feedback


class Runtime:
    def __init__(self):
        import threading
        self.cancel = threading.Event()
        self.driver = object()
        self.calls = []
        self.owned = False
        self.busy = False
        self.available = True
        self.q = (30,55,-65,18,50,-12)
        self.stamp = time.time()

    def require_motion_permission(self):
        if not self.available:
            raise RuntimeError('permission_revoked')

    def read_monitor_snapshot(self):
        return {}

    @contextmanager
    def operation(self,name,action):
        if self.busy:
            raise RuntimeError('driver_busy')
        assert not self.owned
        self.owned=True
        try:
            yield
        finally:
            self.owned=False

    def get_state(self,*args,**kwargs):
        return SimpleNamespace(joints_deg=self.q,feedback_time=time.time())

    def send(self,driver,target,speed,kind,permission,**kwargs):
        assert self.owned
        permission()
        kwargs.get('on_submission',lambda:None)()
        self.calls.append((target,kwargs.get('hold',False)))
        stamp = time.time()
        self.q = target
        return stamp


class ExecutorTests(unittest.TestCase):
    def setUp(self):
        self.runtime=Runtime()
        self.config=dict(execution_enabled=True,right_can_interface='test',
                         workspace_mm=[[-1000,-1000,-1000],[1000,1000,1000]],obstacles_mm=[])
        q=self.runtime.q
        self.path=[dict(ms=0,joints_deg=q),dict(ms=40,joints_deg=(q[0]+.04,*q[1:]))]
        self.duration=servo_adapter.schedule(self.path)[1]['proposed_ms']
        self.runner=executor.Executor(self.runtime,self.config,lambda *a,**kw:(self.path,10),
                                      lambda *a:(tuple(map(math.radians,q)),[[-180,180]]*6))

    def run_task(self, send=None, duration=None):
        with patch('agilex.piper.intent_motion.checked_state',self.runtime.get_state), \
             patch('agilex.piper.user_motion.require_controller_idle'), \
             patch('agilex.piper.user_motion.send_target',send or self.runtime.send), \
             patch('agilex.piper.user_motion.failure_feedback',return_value={}):
            r=self.runner.launch({},self.duration if duration is None else duration,True)
            self.assertEqual(r['state'],'planning')
            for _ in range(500):
                result=self.runner.status()
                if result['state'] not in ('planning','running'):
                    self.assertFalse(self.runtime.owned)
                    return result
                time.sleep(.005)
            self.fail('worker did not finish')

    def test_disabled_and_confirmation(self):
        self.config['execution_enabled']=False
        c=card.Card('test',self.runtime.read_monitor_snapshot,self.runner)
        result=c.dispatch('execute',{'confirm_motion':True,'accepted_ms':self.duration})
        self.assertEqual(result['reason'],'trajectory_execution_disabled')
        self.assertFalse(self.runtime.calls)
        self.config['execution_enabled']=True
        with self.assertRaisesRegex(ValueError,'confirmation'):
            self.runner.launch({},self.duration,False)

    def test_complete(self):
        result=self.run_task()
        self.assertEqual(result['state'],'completed',result)
        self.assertEqual(result['frames_sent'],2)
        self.assertTrue(result['executed'])
        self.assertEqual(len(self.runtime.calls),2)

    def test_duration_and_collision_fail_before_send(self):
        result=self.run_task(duration=self.duration+50)
        self.assertEqual(result['reason'],'duration_not_accepted')
        self.config['obstacles_mm']=[[[-1000,-1000,-1000],[1000,1000,1000]]]
        result=self.run_task()
        self.assertEqual(result['reason'],'workcell_obstacle')
        self.assertEqual(self.runtime.calls,[])

    def test_cancel_after_first_submission(self):
        def send(*a,**kw):
            r=self.runtime.send(*a,**kw)
            if not kw.get('hold'):
                self.runner.stop()
            return r
        result=self.run_task(send)
        self.assertEqual(result['state'],'stop_unconfirmed')
        self.assertTrue(result['hold_submitted'])
        self.assertEqual([hold for _,hold in self.runtime.calls],[False,True])

    def test_permission_loss_during_motion(self):
        def send(*a,**kw):
            r=self.runtime.send(*a,**kw)
            self.runtime.available=False
            return r
        result=self.run_task(send)
        self.assertEqual(result['state'],'stop_unconfirmed')
        self.assertFalse(result['hold_submitted'])
        self.assertEqual(len(self.runtime.calls),1)

    def test_tracking_timeout_stops_sequence(self):
        def send(*a,**kw):
            previous=self.runtime.q
            r=self.runtime.send(*a,**kw)
            if not kw.get('hold'):
                # The second target has moved away from the first measurement.
                self.runtime.q=previous
                if len(self.runtime.calls)==2:
                    self.runtime.q=(previous[0]-.2,*previous[1:])
            return r
        result=self.run_task(send)
        self.assertEqual(result['state'],'stop_unconfirmed')
        self.assertEqual(result['reason'],'trajectory_tracking_timeout')
        self.assertTrue(result['hold_submitted'])

    def test_busy_runtime_rejects_without_sending(self):
        self.runtime.busy=True
        result=self.run_task()
        self.assertEqual(result['state'],'failed')
        self.assertEqual(self.runtime.calls,[])

    def test_stale_feedback_before_first_send(self):
        self.runtime.get_state=lambda *a,**kw:SimpleNamespace(
            joints_deg=self.runtime.q,feedback_time=time.time()-1)
        result=self.run_task()
        self.assertEqual(result['reason'],'trajectory_feedback_stale')
        self.assertFalse(self.runtime.calls)

    def test_readiness_lists_all_static_and_live_blockers(self):
        self.config.update(execution_enabled=False, workspace_mm=None)
        snapshot = feedback()
        snapshot.update(connected=False, fresh=False, can_interface='can_b')
        self.runner.validator = card.validate
        c = card.Card('test', lambda: snapshot, self.runner)
        result = c.dispatch('execution_readiness', {})
        self.assertEqual(result['state'], 'blocked')
        self.assertEqual(set(result['execution_blockers']),
                         {'trajectory_execution_disabled','driver_motion_disabled',
                          'workcell_unconfigured','driver_disconnected'})
        self.assertFalse(result['motion_output'])
        self.assertEqual(self.runtime.calls, [])

    def test_readiness_does_not_start_motion(self):
        snapshot = feedback()
        snapshot.update(can_interface='test', motion_enabled=True,
                        control_mode='CAN_CTRL(0x1)', enabled=[True]*6)
        snapshot['faults']['teach_status']='DISABLED(0x0)'
        self.runner.validator = card.validate
        c = card.Card('test', lambda: snapshot, self.runner)
        result = c.dispatch('execution_readiness', {})
        self.assertEqual(result['state'], 'preflight_ready', result)
        self.assertTrue(result['execution_ready'])
        self.assertFalse(result['executed'])
        self.assertEqual(self.runtime.calls, [])

    def test_preview_checks_configured_obstacles(self):
        self.config['obstacles_mm']=[[[-1000,-1000,-1000],[1000,1000,1000]]]
        snapshot = feedback()
        snapshot.update(can_interface='test',motion_enabled=True,
                        control_mode='CAN_CTRL(0x1)',enabled=[True]*6)
        snapshot['faults']['teach_status']='DISABLED(0x0)'
        self.runner.validator = card.validate
        c = card.Card('test',lambda:snapshot,self.runner)
        result = c.dispatch('preview', {'width_mm':10,'height_mm':10,'duration_s':10})
        self.assertEqual(result['state'],'preview_only',result)
        self.assertEqual(result['workcell_preview'],'blocked')
        self.assertIn('workcell_obstacle',result['execution_blockers'])
        self.assertFalse(result['execution_ready'])

    def test_table_clearance_and_envelope(self):
        from agilex.piper.trajectory import arm
        self.config['table_z_mm']=0
        executor.Workcell(self.config).check(arm.HOME)
        envelope=executor.sampled_envelope([arm.HOME])
        self.assertLess(envelope['all_links_mm'][0][2],0)
        self.assertGreater(envelope['moving_links_mm'][0][2],0)
        self.config['table_z_mm']=100
        with self.assertRaisesRegex(ValueError,'table_collision'):
            executor.Workcell(self.config).check(arm.HOME)
        self.config['table_z_mm']=None
        with self.assertRaisesRegex(ValueError,'table_height_unconfigured'):
            executor.Workcell(self.config)

    def test_readiness_reports_j5_violation(self):
        snapshot=feedback()
        snapshot.update(can_interface='test',motion_enabled=True,
                        control_mode='CAN_CTRL(0x1)',enabled=[True]*6)
        snapshot['faults']['teach_status']='DISABLED(0x0)'
        snapshot['joints_deg'][4]=75.924
        self.runner.validator=card.validate
        c=card.Card('test',lambda:snapshot,self.runner)
        result=c.dispatch('execution_readiness',{})
        self.assertIn('joint_limit',result['execution_blockers'])
        self.assertEqual(result['joint_limit_violations'][0]['joint'],5)
        self.assertAlmostEqual(result['joint_limit_violations'][0]['actual_deg'],75.924)

    def test_explicit_left_arm_identity(self):
        side,binding=executor.target_binding(dict(target_arm='left',target_can_interface='can_b'))
        snapshot=feedback()
        snapshot['can_interface']='can_b'
        c=card.Card(binding,lambda:snapshot,arm_side=side)
        result=c.dispatch('get_status',{})
        self.assertEqual(result['arm'],'left')
        self.assertEqual(result['state'],'feedback_available')
        self.assertEqual(executor.target_binding({'right_can_interface':'legacy'}),('right','legacy'))
        self.assertEqual(executor.target_binding({'target_arm':'left','right_can_interface':'legacy'}),('left',''))

    def test_deadline_rejects_slow_preview_and_execution(self):
        self.config['execution_deadline_s']=10
        snapshot=feedback()
        snapshot.update(can_interface='test',motion_enabled=True,
                        control_mode='CAN_CTRL(0x1)',enabled=[True]*6,
                        joints_deg=[-3.187,86.937,-94.92,2.583,23.924,2.007])
        snapshot['faults']['teach_status']='DISABLED(0x0)'
        self.runner.validator=card.validate
        c=card.Card('test',lambda:snapshot,self.runner)
        result=c.dispatch('preview',{})
        self.assertEqual(result['state'],'preview_only',result)
        self.assertIn('execution_deadline_exceeded',result['execution_blockers'])
        self.assertFalse(result['execution_ready'])
        timing=result['offline_servo_timing']
        self.assertGreater(timing['minimum_ms_at_step_limit'],10000)
        self.assertGreater(timing['requested_peak_step_deg_at_20hz'],timing['step_limit_deg'])
        result=c.dispatch('execute',{'accepted_ms':timing['proposed_ms'],'confirm_motion':True})
        self.assertEqual(result['reason'],'execution_deadline_exceeded')
        self.assertEqual(self.runtime.calls,[])
