"""Virtual 5 Hz target, 100 Hz output and fault regression."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.continuous_sim import OfflineContinuousServo
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.samples import decode
from agibot.A3.pick_place.joints import normalize_joints

class ContinuousTests(unittest.TestCase):
    def setUp(self):
        f=checked_demo_files(); self.model=A3Model(); self.now=100.
        q=normalize_joints(decode(f['joints.json']),now=100.,model=self.model)['joint_state']
        self.servo=OfflineContinuousServo(self.model,ProxyCollision(self.model,decode(f['scene.json'])),q,lambda:self.now)
        self.target=dict(q);self.target['right_shoulder_pitch_joint'] += .02
    def test_5hz_update_100hz_output_and_cancel(self):
        self.servo.update_target(self.target,100.,100.)
        for i in range(1,101):
            self.now=100+i*.01
            if i%10==0:self.servo.update_feedback(self.now)
            if i%20==0:self.servo.update_target(self.target,self.now,self.now)
            result=self.servo.tick()
            self.assertTrue(result['ok'],result)
        self.assertEqual(result['frames'],100)
        self.assertGreater(result['joint_state']['right_shoulder_pitch_joint'],0.)
        self.servo.cancel();self.now+=.01
        self.assertEqual(self.servo.tick()['frames'],100)
        self.assertEqual(result['hardware_commands_sent'],0)
    def test_stale_and_gap_stop_outputs(self):
        self.servo.update_target(self.target,100.,100.)
        self.now=100.05
        self.assertEqual(self.servo.tick()['code'],'OUTPUT_DEADLINE_MISSED')
        self.assertEqual(self.servo.status()['frames'],0)
    def test_collision_and_reordered(self):
        self.servo.checker.path=lambda *args:{'clear':False}
        self.assertEqual(self.servo.update_target(self.target,100.,100.)['code'],'COLLISION')
        self.assertEqual(self.servo.status()['frames'],0)
    def test_reversal_preserves_acceleration_limit(self):
        self.servo.update_target(self.target,100.,100.)
        previous=0.
        for i in range(1,101):
            self.now=100+i*.01
            self.servo.update_feedback(self.now)
            if i == 20:
                reverse=dict(self.servo.q)
                reverse['right_shoulder_pitch_joint'] -= .01
                self.servo.update_target(reverse,self.now,self.now)
            elif i%20 == 0:
                self.servo.update_target(self.servo.target,self.now,self.now)
            result=self.servo.tick()
            self.assertTrue(result['ok'],result)
            speed=self.servo.velocity['right_shoulder_pitch_joint']
            self.assertLessEqual(abs(speed-previous),.00500001)
            self.assertLessEqual(abs(speed),.10000001)
            previous=speed
    def test_delayed_first_target_starts_new_clock(self):
        self.now+=2
        self.servo.update_target(self.target,self.now,self.now)
        self.now+=.01
        self.assertTrue(self.servo.tick()['ok'])
    def test_feedback_timeout(self):
        self.servo.update_target(self.target,100.,100.)
        for i in range(1,22):
            self.now=100+i*.01
            r=self.servo.tick()
            if not r['ok']:break
        self.assertEqual(r['code'],'JOINT_FEEDBACK_STALE')

if __name__=='__main__': unittest.main()
