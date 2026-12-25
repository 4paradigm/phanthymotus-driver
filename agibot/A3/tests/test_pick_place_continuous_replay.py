"""End-to-end virtual visual updates, target movement and invalid input."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.continuous_replay import ContinuousVisionReplay
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.samples import decode
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.joints import normalize_joints

class ContinuousReplayTests(unittest.TestCase):
    def setUp(self):
        files=checked_demo_files(); model=A3Model(); self.now=100.
        q=normalize_joints(decode(files['joints.json']),now=100.,model=model)['joint_state']
        self.replay=ContinuousVisionReplay(model,ProxyCollision(model,decode(files['scene.json'])),q,lambda:self.now)
        self.goal=model.forward(q)[0][model.tip][:3,3]+np.array([.025,0,0])
    def frame(self):
        return {'ok':True,'image_stamp':self.now-.1,'depth_stamp':self.now-.1,'target_label':'cup',
                'preview':{'waypoints_m':{'approach':self.goal.tolist()}}}
    def test_moving_target_100hz_and_cancel(self):
        self.assertTrue(self.replay.observe(self.frame())['ok'])
        for i in range(1,81):
            self.now=100+i*.01
            if i%20==0:
                self.goal += np.array([.001,0,0])
                self.assertTrue(self.replay.observe(self.frame())['ok'])
            result=self.replay.tick()
            self.assertTrue(result['ok'],result)
        self.assertEqual(result['frames'],80)
        self.assertEqual(result['visual_updates'],5)
        self.assertEqual(result['hardware_commands_sent'],0)
        self.replay.cancel();self.assertEqual(self.replay.tick()['frames'],80)
    def test_tracking_resumes_after_convergence(self):
        self.goal=self.replay.planner.model.forward(self.replay.executor.q)[0][self.replay.planner.model.tip][:3,3].copy()
        self.replay.observe(self.frame())
        for i in range(1,81):
            self.now=100+i*.01
            if i%20==0:
                if i==80:self.goal += np.array([.015,0,0])
                result=self.replay.observe(self.frame())
                self.assertTrue(result['ok'],result)
            self.replay.tick()
        self.assertEqual(self.replay.detection_count,5)
        self.assertEqual(self.replay.planner.state,'tracking')
        self.assertGreater(max(abs(self.replay.executor.target[n]-self.replay.executor.q[n]) for n in self.replay.executor.q),0)
    def test_invalid_observation_stops(self):
        result=self.replay.observe({'ok':True})
        self.assertEqual(result['code'],'INVALID_OBSERVATION')
        self.assertEqual(result['hardware_commands_sent'],0)
    def test_target_loss_immediately_stops(self):
        self.replay.observe(self.frame());self.now+=.01;self.replay.tick()
        self.assertEqual(self.replay.observe(None)['code'],'TARGET_LOST')
        self.now+=.01;self.assertEqual(self.replay.tick()['frames'],1)
    def test_stale_detection_and_output_gap_fail_closed(self):
        self.replay.observe(self.frame()); self.now+=.7
        self.assertFalse(self.replay.observe(self.frame())['ok'])
        self.setUp();self.replay.observe(self.frame());self.now+=.05
        self.assertEqual(self.replay.tick()['code'],'OUTPUT_DEADLINE_MISSED')

if __name__=='__main__':unittest.main()
