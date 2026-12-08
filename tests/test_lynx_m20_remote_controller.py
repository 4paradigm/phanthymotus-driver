import sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from remote_controller import convert,AXES
def msg(**kw):
    return N(data=N(**({k:0. for k in AXES}|kw)))
class RemoteTest(unittest.TestCase):
    def test_nonzero_not_takeover(self):
        s,_=convert(msg(x=.7))
        self.assertTrue(s["nonzero_input"])
        self.assertIsNone(s["operator_active"])
        self.assertIsNone(s["takeover"])
        self.assertIsNone(s["connected"])
    def test_neutral_not_proof_of_no_operator(self):
        s,_=convert(msg())
        self.assertFalse(s["nonzero_input"])
        self.assertIsNone(s["operator_active"])
    def test_invalid_axes(self):
        for v in (1.01,float("inf"),float("nan")):
            with self.assertRaises(ValueError):convert(msg(x=v))
