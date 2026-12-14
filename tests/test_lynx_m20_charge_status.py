import sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"))
from charge_status import project_ros,ChargeStatus,dispatch_status
from charge_protocol import read_native_charge

def response(code):
    return {"PatrolDevice":{"Type":1002,"Command":6,"Items":{"BasicStatus":{"Charge":code}}}}

class ChargeStatusTests(unittest.TestCase):
    def test_ros_not_native_enum(self):
        s=project_ros({"state":2,"error_code":0},1)
        self.assertTrue(s["valid"])
        self.assertIsNone(s["reported_charging"])
        self.assertIsNone(s["dock_detected"])
    def test_missing_and_stale(self):
        c=ChargeStatus()
        self.assertEqual("waiting",c.snapshot()["data_status"])
        c.update({"state":0,"error_code":0})
        self.assertEqual("fresh",c.snapshot()["data_status"])
        c.received-=4
        self.assertEqual("stale",c.snapshot()["data_status"])
        self.assertIsNone(c.snapshot()["sample"])
        c.update({"state":True,"error_code":0})
        self.assertEqual("invalid",c.snapshot()["data_status"])
    def test_native_exact_fields(self):
        n=Mock()
        for i in range(6):
            n.request.return_value=response(i)
            v=read_native_charge(n)
            self.assertEqual(i==2,v["reported_charging"])
            self.assertEqual(i in (2,5),v["reported_docked"])
            self.assertIsNone(v["dock_detected"])
        n.request.assert_called_with(1002,6)
        n.request.return_value=response(999)
        self.assertEqual("invalid",read_native_charge(n)["data_status"])
        for bad in (response(True),{"PatrolDevice":{"Type":1002,"Command":6,"Items":{}}}):
            n.request.return_value=bad
            with self.assertRaises(ValueError):read_native_charge(n)
    def test_no_native_query_on_info_or_disabled(self):
        n=N(streams={"charge_status":{"topic":"/r/charge","format":"data/json"}},config={},charge_status=ChargeStatus(),native=Mock())
        self.assertEqual("waiting",dispatch_status(n,"info")["state"])
        self.assertEqual("disabled",dispatch_status(n,"query")["native_status"])
        n.native.request.assert_not_called()
        n.config["charge_status_native_query"]=True
        n.native.request.return_value=response(2)
        self.assertTrue(dispatch_status(n,"query")["native"]["reported_charging"])
        self.assertEqual("idle",dispatch_status(n,"stop")["state"])
        n.native.request.side_effect=OSError()
        self.assertEqual("unavailable",dispatch_status(n,"query")["native_status"])
