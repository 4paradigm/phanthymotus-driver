import json
import math
import unittest
from .test_card import card, feedback
from agilex.piper.trajectory import servo_adapter as sa

BOUNDS = [(-150,150),(0,180),(-170,0),(-100,100),(-70,70),(-120,120)]



def descriptor():
    return dict(control_interface=sa.SCHEMA, mode='joint_position', dof=6,
                joint_names=list(sa.NAMES), units=dict(angle='rad',linear='m',time='s'),
                limits=dict(lower=[math.radians(a) for a,b in BOUNDS],
                            upper=[math.radians(b) for a,b in BOUNDS],
                            max_delta_per_step=[math.radians(.1)]*6),
                rate=dict(max_hz=20,expected_hz=20,watchdog_ms=250,max_obs_age_ms=300),
                force_torque=None)


def observation(values,stamp):
    return dict(schema=sa.SCHEMA,kind='joint_state',dof=6,joint_names=list(sa.NAMES),
                values=list(values),stamp_ms=stamp)


class ServoTests(unittest.TestCase):
    def setUp(self):
        self.info = dict(state='armed',input=sa.TOPIC,applied_frames=0,control_interface=descriptor())
        self.path = [dict(ms=i*40,joints_deg=[30+i*.12,55,-65,18,50,-12]) for i in range(3)]
        self.frames,self.report = sa.schedule(self.path)

    def session(self):
        return sa.Session(self.path,self.info,self.report['proposed_ms'])

    def test_card(self):
        c = card.Card('fixture',feedback)
        for action in ('arm','disarm','execute','bind'):
            self.assertEqual(c.dispatch(action,{})['state'],'blocked')
        result = c.dispatch('preview',{})
        self.assertTrue(result['offline_servo_timing']['retimed'])
        self.assertFalse(result['motion_output'])

    def test_contract(self):
        for change in (dict(joint_names=list(reversed(sa.NAMES))),dict(mode='joint_velocity'),
                       dict(units=dict(angle='deg',linear='m',time='s')),dict(dof=7)):
            with self.assertRaises(ValueError):
                sa.contract(dict(control_interface=dict(descriptor(),**change)))
        with self.assertRaisesRegex(ValueError,'duration_not_accepted'):
            sa.Session(self.path,self.info,80)
        self.path[-1]['joints_deg'][1] = 181
        with self.assertRaisesRegex(ValueError,'servo_limit'):
            self.session_for_path()

    def session_for_path(self):
        return sa.Session(self.path,self.info,sa.schedule(self.path)[1]['proposed_ms'])

    def test_cancel_and_latching(self):
        obs = observation(self.frames[0],1000)
        for change in (dict(state='idle'),dict(input='/another'),dict(applied_frames=1),
                       dict(last_drop='expired'),dict(previous_hold_error='unconfirmed')):
            s = self.session()
            with self.assertRaises(ValueError):
                s.encode(dict(self.info,**change),obs,1000)
            with self.assertRaisesRegex(ValueError,'session_closed'):
                s.encode(self.info,obs,1000)
        s = self.session()
        s.cancel()
        with self.assertRaises(ValueError):
            s.encode(self.info,obs,1000)

    def test_freshness_and_tracking(self):
        for stamp,now in [(1000,1050),(1050,1049),(1150,1150),(1200,1300),(1051,1050)]:
            s = self.session()
            s.encode(self.info,observation(self.frames[0],1000),1000)
            with self.assertRaises(ValueError):
                s.encode(dict(self.info,state='streaming',applied_frames=1),
                         observation(self.frames[0],stamp),now)
        for change in (dict(values=[0]*6),dict(values=[math.nan]*6),dict(joint_names=[])):
            with self.assertRaises(ValueError):
                self.session().encode(self.info,dict(observation(self.frames[0],1000),**change),1000)

    def test_full_sequence(self):
        from common.control import ControlSink, Verdict
        raw = descriptor()
        q,_ = card.validate(feedback(),'fixture')
        path,_ = card.preview(q,BOUNDS)
        frames,report = sa.schedule(path)
        print('release timing',report)
        s = sa.Session(path,self.info,report['proposed_ms'])
        now = 1700000000000
        applied = []
        sink = ControlSink(raw,lambda row,grip:applied.append(row),
                    clock=lambda:now,wall_clock=lambda:now,require_observation=True,
                    min_stamp_ms=now,future_tolerance_ms=10,
                    max_ttl_ms=250,hold_on_command_expiry=True,require_live_lease=True)
        sink.rebase(frames[0])
        for i,frame in enumerate(frames):
            info = dict(self.info,state='streaming' if i else 'armed',applied_frames=i)
            payload = s.encode(info,observation(applied[-1] if applied else frames[0],now-2),now)
            self.assertNotIn('gripper',json.loads(payload))
            self.assertIsNone(sink.tick())
            outcome = sink.submit(json.loads(payload))
            self.assertEqual(outcome.verdict,Verdict.APPLIED)
            self.assertEqual(tuple(applied[-1]),frame)
            now += 50
        self.assertTrue(s.closed)
        self.assertEqual(len(applied),len(frames))
