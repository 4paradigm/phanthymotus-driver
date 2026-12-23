"""No ROS/network: commissioned card contract, rate limiting and stop receipts."""
import sys
from pathlib import Path
import threading
import unittest
from copy import deepcopy
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place.arm_test import ArmCardProbe, ARM_NAMES
from agibot.A3.pick_place import PickPlacePlugin

class Arm:
    def __init__(self): self.calls=[]; self.stop_ok=True; self.reject=False
    def dispatch(self, action, args):
        self.calls.append((action,deepcopy(args)))
        if action=='stop': return {'state':'idle' if self.stop_ok else 'error'}
        return {'state':'rejected' if self.reject else 'published'}

class ProbeTests(unittest.TestCase):
    def setUp(self):
        self.now=100.;self.mono=0.;self.arm=Arm()
        self.packet={'header':{'stamp':{'sec':100,'nanosec':0}},'name':list(ARM_NAMES),'position':[0.]*14}
        self.config={'hardware_execution_enabled':True,'arm_test_enabled':True,'arm_test_handover_confirmed':True}
        self.probe=ArmCardProbe(self.arm,lambda:self.packet,self.config,lambda:self.now,lambda:self.mono)
    def run_probe(self, action='arm_test_hold', **kw):
        return self.probe.run(action,'SOFT_OBJECT_SUPERVISED',**kw)
    def test_preview_works_with_hardware_disabled_and_never_dispatches(self):
        from types import SimpleNamespace
        card = PickPlacePlugin(nodes=SimpleNamespace(_joint_cache={"arm_state":self.packet}),
                               arm_control=self.arm, clock=lambda:self.now)
        result=card.dispatch("arm_test_preview",{"test_joint":"right_elbow_joint","delta_rad":.005})
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["target_rad"]["right_elbow_joint"], .005)
        self.assertNotIn("left", result["command"])
        self.assertFalse(result["motion_ready"])
        self.assertEqual(self.arm.calls, [])
        self.assertIn("arm_test_preview",card.get_tool()["inputSchema"]["properties"]["action"]["enum"])

    def test_preview_rejects_invalid_or_stale_target_without_dispatch(self):
        for kwargs in ({"delta":.005}, {"joint":"head_yaw_joint","delta":.005},
                       {"joint":"right_elbow_joint","delta":float('nan')}, {"duration_ms":True}):
            self.assertFalse(self.probe.preview(**kwargs)["ok"])
        self.now=101.
        self.assertEqual(self.probe.preview()["code"],"ARM_FEEDBACK_STALE")
        self.assertEqual(self.arm.calls, [])

    def test_target_configuration_exposed_to_other_callers(self):
        card = PickPlacePlugin()
        self.assertEqual(card.dispatch("configure_target", {"target_label": " "})["code"], "TARGET_LABEL_REQUIRED")
        self.assertTrue(card.dispatch("configure_target", {"target_label": " cup ", "target_id": "7"})["ok"])
        self.assertEqual(card.dispatch("target_info", {})["target"], {"target_label": "cup", "target_id": "7"})
        schema = card.get_tool()["inputSchema"]
        self.assertIn("target_info", schema["properties"]["action"]["enum"])
        self.assertIn("target_label", schema["x-action-params"]["configure_target"]["params"])

    def test_live_send_rebuilds_target_after_preview(self):
        self.probe.preview("right_elbow_joint",.005)
        self.packet["position"][10]=.1
        self.assertTrue(self.run_probe("arm_test_move",joint="right_elbow_joint",delta=.005)["ok"])
        self.assertAlmostEqual(self.arm.calls[0][1]["right"][3],.105)

    def test_hold_both_arms_and_no_repeated_rpc(self):
        self.assertTrue(self.run_probe()['ok'])
        self.assertEqual(self.arm.calls[0][1],{'left':[0.]*7,'right':[0.]*7,'duration_ms':200})
        self.assertEqual(self.run_probe()['code'],'RPC_RATE_LIMIT')
        self.assertEqual(len(self.arm.calls),1)
        self.mono=5.
        self.assertTrue(self.run_probe()['ok'])
    def test_move_limit_and_fresh_baseline(self):
        self.assertTrue(self.run_probe('arm_test_move',joint='right_elbow_joint',delta=.005)['ok'])
        self.assertEqual(self.arm.calls[0][1]['right'][3],.005)
        self.setUp()
        self.assertTrue(self.run_probe('arm_test_move',joint='right_elbow_joint',delta=.1)['ok'])
        self.assertEqual(self.arm.calls[0][1]['right'][3], .1)
        self.setUp()
        self.assertFalse(self.run_probe('arm_test_move',joint='right_elbow_joint',delta=.101)['ok'])
        self.assertFalse(self.arm.calls)
    def test_missing_and_stale_reject_before_send(self):
        self.now=101.
        self.assertEqual(self.run_probe()['code'],'ARM_FEEDBACK_STALE')
        self.assertFalse(self.arm.calls)
    def test_stop_failure_and_retry(self):
        self.run_probe();self.arm.stop_ok=False
        r=self.probe.stop()
        self.assertFalse(r['ok']);self.assertFalse(r['software_stop_confirmed'])
        self.arm.stop_ok=True
        self.assertTrue(self.probe.stop()['software_stop_confirmed'])
    def test_cancel_during_inflight_send(self):
        entered=threading.Event();release=threading.Event();base=self.arm.dispatch
        def blocking(action,args):
            if action=='send': entered.set();release.wait(2)
            return base(action,args)
        self.arm.dispatch=blocking
        thread=threading.Thread(target=self.run_probe);thread.start()
        self.assertTrue(entered.wait(1));self.probe.request_stop();release.set();thread.join(2)
        self.assertFalse(thread.is_alive());self.assertEqual(self.arm.calls[-1][0],'stop')
        count=len(self.arm.calls);self.run_probe();self.assertEqual(len(self.arm.calls),count)
    def test_public_card_schema_and_input_cache(self):
        from types import SimpleNamespace
        node = SimpleNamespace(_joint_cache={"arm_state": self.packet})
        card = PickPlacePlugin(self.config, nodes=node, arm_control=self.arm, clock=lambda:self.now)
        actions = card.get_tool()["inputSchema"]["properties"]["action"]["enum"]
        self.assertIn("arm_test_move", actions)
        result = card.dispatch("arm_test_hold", {"confirm":"SOFT_OBJECT_SUPERVISED", "test_duration_ms":1000})
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.arm.calls[0][1]["duration_ms"],1000)
        self.assertTrue(card.dispatch("arm_test_stop", {})["software_stop_confirmed"])
        self.assertTrue(card.dispatch("arm_test_reset", {})["ok"])
        self.assertEqual(card.dispatch("arm_test_hold", {"confirm":"SOFT_OBJECT_SUPERVISED"})["code"], "RPC_RATE_LIMIT")

    def test_default_gate_and_failed_send_limit(self):
        card=PickPlacePlugin()
        self.assertEqual(card.dispatch('arm_test_hold',{'confirm':'SOFT_OBJECT_SUPERVISED'})['code'],'HARDWARE_EXECUTION_DISABLED')
        self.arm.reject=True
        self.run_probe();self.arm.reject=False
        self.probe.cancelled.clear()
        self.assertEqual(self.run_probe()['code'],'RPC_RATE_LIMIT')

if __name__=='__main__': unittest.main()
