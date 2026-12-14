import sys, unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import Mock
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from localization_status import matching_error,code,Localization
class LocalizationTest(unittest.TestCase):
    def test_sentinel_and_nonfinite(self):
        s,_=matching_error(N(data=[3.4028234663852886e38,0.,float("nan")]))
        self.assertEqual([None,0.,None],s["matching_error"])
        self.assertIsNone(s["localization_reliable"])
        self.assertFalse(s["units_verified"])
    def test_raw_code(self):
        s,_=code(N(data=101))
        self.assertEqual(101,s["status_code_raw"])
        self.assertIsNone(s["localization_reliable"])
    def test_invalid_vector(self):
        for v in ([],[0]*33):
            with self.assertRaises(ValueError): matching_error(N(data=v))
    def test_optional_missing_and_stale(self):
        p=Localization(None,"r",{},[("match","/LOCATION_STATUS/MATCHING_ERROR",object,matching_error)],["missing"])
        self.assertEqual(["missing"],p.info()["unavailable_sources"])
        self.assertFalse(p.info()["ready"])
        self.assertEqual("error",p.dispatch("start",{})["state"])
        p.running=True
        p.samples["match"]=(-1000000,{"a":1})
        self.assertIsNone(p.info()["channels"]["match"]["sample"])
