"""Staged goals reuse only the arm card dispatch contract."""
import threading
import unittest
from unittest import mock
from copy import deepcopy
from types import SimpleNamespace

from agibot.A3.pick_place.arm_test import ARM_NAMES
from agibot.A3.pick_place.smooth_arm import StagedArmOutput
from agibot.A3.pick_place import PickPlacePlugin


class StagedTests(unittest.TestCase):
    def setUp(self):
        self.q = dict.fromkeys(ARM_NAMES, 0.)
        self.calls = []
        self.now = 0.
        self.cancel = threading.Event()
        def dispatch(action, args):
            self.calls.append((action,deepcopy(args)))
            if action == "stop":
                return {"state":"idle"}
            self.q = dict(zip(ARM_NAMES,args["left"]+args["right"]))
            return {"state":"published"}
        self.arm = SimpleNamespace(dispatch=dispatch)
        def wait(seconds):
            self.now += seconds
            return self.cancel.is_set()
        self.output = StagedArmOutput(self.arm,lambda:dict(self.q),cancelled=self.cancel,
                                      clock=lambda:self.now,wait=wait)
        self.args={"left":[0.]*7,"right":[.05]+[0.]*6,"duration_ms":200}

    def test_small_move_sends_one_target_and_left_stays_fixed(self):
        result=self.output.dispatch("send",self.args)
        self.assertEqual(result["state"],"published")
        self.assertEqual(len(self.calls),1)
        previous=0.
        for action,args in self.calls:
            self.assertEqual(action,"send")
            self.assertEqual(args["left"],[0.]*7)
            self.assertLessEqual(abs(args["right"][0]-previous),.100001)
            previous=args["right"][0]
        self.assertAlmostEqual(previous,.05)
        self.assertEqual(self.output.status()["completed_stages"],len(self.calls))

    def test_feedback_error_blocks_later_goals(self):
        def wait(seconds):
            self.q["left_elbow_joint"] += .04
            return False
        self.output.wait=wait
        with self.assertRaisesRegex(ValueError,"TRACKING_ERROR"):
            self.output.dispatch("send",self.args)
        self.assertEqual(len(self.calls),1)

    def test_cancellation_stops_sequence(self):
        self.output.wait=lambda seconds:self.cancel.set() or True
        with self.assertRaisesRegex(InterruptedError,"CANCELLED"):
            self.output.dispatch("send",self.args)
        self.assertEqual(len(self.calls),1)

    def test_public_entry_uses_existing_arm_only(self):
        packet={"header":{"stamp":{"sec":100,"nanosec":0}},"name":list(ARM_NAMES),"position":[0.]*14}
        def dispatch(action,args):
            reply=self.arm.dispatch(action,args)
            if action=="send":
                packet["position"]=[self.q[n] for n in ARM_NAMES]
            return reply
        card=PickPlacePlugin({"hardware_execution_enabled":True,"arm_test_enabled":True,
                              "arm_test_handover_confirmed":True},
            nodes=SimpleNamespace(_joint_cache={"arm_state":packet}),
            arm_control=SimpleNamespace(dispatch=dispatch),clock=lambda:100.)
        with mock.patch('agibot.A3.pick_place.smooth_arm.StagedArmOutput',return_value=self.output):
            result=card.dispatch("arm_test_smooth",{"confirm":"SOFT_OBJECT_SUPERVISED",
                "test_joint":"right_shoulder_pitch_joint","delta_rad":.05,"test_duration_ms":200})
        self.assertTrue(result["ok"],result)
        self.assertEqual(result["hardware_commands_sent"],len(self.calls))

    def test_rejected_stage_prevents_following_calls(self):
        def reject(action,args):
            self.calls.append((action,deepcopy(args)))
            return {"state":"rejected"}
        self.arm.dispatch=reject
        with self.assertRaisesRegex(ValueError,"ARM_SEND_REJECTED"):
            self.output.dispatch("send",self.args)
        self.assertEqual(len(self.calls),1)
        self.assertEqual(self.output.status()["arm_calls"],0)
        self.assertEqual(self.output.status()["attempted_arm_calls"],1)

    def test_default_hardware_gate(self):
        card=PickPlacePlugin(arm_control=self.arm)
        result=card.dispatch("arm_test_smooth",{"confirm":"SOFT_OBJECT_SUPERVISED",
            "test_joint":"right_shoulder_pitch_joint","delta_rad":.05})
        self.assertEqual(result["code"],"HARDWARE_EXECUTION_DISABLED")
        self.assertEqual(self.calls,[])


if __name__ == "__main__":
    unittest.main()
