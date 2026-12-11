"""Offline candidate tests. Numeric mappings below are synthetic, not firmware values."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as N
from contextlib import nullcontext
from unittest.mock import Mock
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/"deep_robotics"/"lynx_m20")]
from obstacle_avoidance import OOAControl


def config():
    return dict(enabled=True,allow_control=True,service_semantics_verified=True,
                exclusive_control_verified=True,enable_command=123,success_result=456,
                enabled_state=7,disabled_state=8,clear_error_code=9)


def status(state=8,age=0.,fresh=True):
    return {"channels":{"avoidance_status":{"sample":{"state_raw":state,"error_code_raw":9},"age_s":age,"fresh":fresh}}}


class Clock:
    def __init__(self): self.t=10.
    def __call__(self): return self.t
    def advance(self,dt): self.t+=dt


class Contract(unittest.TestCase):
    def test_missing_gates_never_write(self):
        c=Mock()
        for cfg,reader,lease in (({},lambda:status(),lambda:nullcontext(True)),
                                  (config(),None,lambda:nullcontext(True)),
                                  (config(),lambda:status(),None),
                                  (config(),lambda:status(),lambda:nullcontext(False))):
            p=OOAControl(cfg,reader,lease,c,lambda:N())
            self.assertEqual("error",p.dispatch("enable",{"confirm":True})["state"])
            self.assertIsNone(p.dispatch("disable",{}))
            self.assertFalse(p.stop()["disable_sent"])
        c.call_async.assert_not_called()
    def test_stale_unconfirmed_and_enabled(self):
        c=Mock()
        lease=lambda:nullcontext(True)
        p=OOAControl(config(),lambda:status(age=1.),lease,c,lambda:N())
        self.assertEqual("error",p.dispatch("enable",{"confirm":True})["state"])
        p=OOAControl(config(),lambda:status(),lease,c,lambda:N())
        self.assertEqual("error",p.dispatch("enable",{})["state"])
        p=OOAControl(config(),lambda:status(7),lease,c,lambda:N())
        self.assertTrue(p.dispatch("enable",{"confirm":True})["already_enabled"])
        c.call_async.assert_not_called()
    def test_ack_and_new_feedback(self):
        clock=Clock(); c=Mock()
        c.service_is_ready.return_value=True
        f=c.call_async.return_value
        f.done.return_value=True;f.result.return_value=N(result=456)
        def read():return status(7 if clock.t>10 else 8)
        p=OOAControl(config(),read,lambda:nullcontext(True),c,lambda:N(),clock,clock.advance)
        result=p.dispatch("enable",{"confirm":True})
        self.assertTrue(result["feedback_confirmed"])
        self.assertFalse(result["motion_allowed"])
        self.assertEqual(123,c.call_async.call_args.args[0].command)
    def test_timeout_latches_without_retry(self):
        clock=Clock();c=Mock();c.service_is_ready.return_value=True
        c.call_async.return_value.done.return_value=False
        p=OOAControl(config(),lambda:status(),lambda:nullcontext(True),c,lambda:N(),clock,clock.advance)
        self.assertTrue(p.dispatch("enable",{"confirm":True})["outcome_uncertain"])
        self.assertEqual("error",p.dispatch("enable",{"confirm":True})["state"])
        self.assertEqual(1,c.call_async.call_count)
    def test_ack_without_feedback_not_success(self):
        clock=Clock();c=Mock();c.service_is_ready.return_value=True
        f=c.call_async.return_value
        f.done.return_value=True;f.result.return_value=N(result=456)
        p=OOAControl(config(),lambda:status(),lambda:nullcontext(True),c,lambda:N(),clock,clock.advance)
        self.assertEqual("error",p.dispatch("enable",{"confirm":True})["state"])
        self.assertTrue(p.uncertain)
