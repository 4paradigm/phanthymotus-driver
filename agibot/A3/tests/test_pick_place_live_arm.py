from pathlib import Path
import sys
import unittest
from copy import deepcopy
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.live_arm_servo import LiveArmServo
from agibot.A3.pick_place.servo_composed import SimulatedCard
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.pipeline import checked_demo_files
from agibot.A3.pick_place.samples import decode
from agibot.A3.pick_place.joints import normalize_joints
from agibot.A3.pick_place.composed import RIGHT_ARM
from agibot.A3.pick_place import PickPlacePlugin

class LiveAdapterTests(unittest.TestCase):
    def setUp(self):
        files=checked_demo_files(); self.model=A3Model()
        self.q=normalize_joints(decode(files['joints.json']),now=100.,model=self.model)['joint_state']
        self.checker=ProxyCollision(self.model,decode(files['scene.json']))
        self.now=100.; self.age=0.
        self.arm=SimulatedCard('arm',{'position':[]})
        self.mode=SimulatedCard('mode',{})
        self.config={'hardware_execution_enabled':True,'visual_servo_execution_enabled':True,'rate_clock':lambda:self.now}
        self.session=LiveArmServo(self.model,self.checker,self.q,self.arm,self.mode,
            lambda:{'captured_at_s':self.now-self.age,'joint_state':deepcopy(self.q)},lambda:self.now,self.config)
        goal=self.model.forward(self.q)[0][self.model.tip][:3,3]+np.array([.012,0,0])
        self.f={'ok':True,'image_stamp':99.88,'depth_stamp':99.88,'target_label':'fixture',
                'preview':{'waypoints_m':{'approach':goal.tolist()}}}

    def test_bounded_send_and_stop(self):
        r=self.session.step(self.f)
        self.assertEqual(r['state'],'tracking',r)
        self.assertEqual(self.arm.calls[0][0],'send')
        self.assertEqual(self.arm.calls[0][1]['duration_ms'],200)
        self.assertEqual(len(self.arm.calls[0][1]['right']),7)
        self.session.cancel()
        self.assertEqual(self.arm.calls[-1][0],'stop')
        count=len(self.arm.calls)
        self.session.step(self.f)
        self.assertEqual(len(self.arm.calls),count)

    def test_stale_or_missing_inputs_send_nothing(self):
        self.age=.3
        self.assertEqual(self.session.step(self.f)['code'],'JOINT_FEEDBACK_STALE')
        self.assertFalse(self.arm.calls)
        self.setUp()
        self.assertEqual(self.session.step(None)['code'],'VISUAL_FEEDBACK_MISSING')
        self.assertFalse(self.arm.calls)

    def test_tracking_error_stops_owned_stream(self):
        self.session.step(self.f)
        self.q[RIGHT_ARM[0]]+=.1; self.now+=5.
        r=self.session.step({**self.f,'image_stamp':self.now-.12,'depth_stamp':self.now-.12})
        self.assertEqual(r['code'],'TRACKING_ERROR')
        self.assertEqual(self.arm.calls[-1][0],'stop')

    def test_no_outer_mode_rpc_and_five_second_send_limit(self):
        self.session.step(self.f)
        self.assertEqual(self.mode.calls, [])
        for i in range(1, 25):
            self.now = 100. + i * .2
            self.session.step({**self.f, "image_stamp": self.now-.12, "depth_stamp": self.now-.12})
        self.assertEqual(len([x for x in self.arm.calls if x[0] == "send"]), 1)
        self.now = 105.
        self.session.step({**self.f, "image_stamp": self.now-.12, "depth_stamp": self.now-.12})
        self.assertEqual(len([x for x in self.arm.calls if x[0] == "send"]), 2)
        self.assertEqual(self.mode.calls, [])
        self.assertEqual(len(self.arm.calls[0][1]["left"]), 7)

    def test_stop_rejection_stays_fault(self):
        self.session.step(self.f)
        self.arm.dispatch = lambda action, args: {"state": "error"}
        result = self.session.cancel()
        self.assertFalse(result["ok"])
        self.assertFalse(result["software_stop_confirmed"])
        self.assertTrue(self.session.owned)

    def test_public_default_disabled(self):
        card=PickPlacePlugin()
        for action in ('servo_live_prepare','servo_live_step'):
            self.assertEqual(card.dispatch(action,{'confirm':'SOFT_OBJECT_SUPERVISED'})['code'],'HARDWARE_EXECUTION_DISABLED')

if __name__=='__main__': unittest.main()
