import sys,unittest
from pathlib import Path
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from gas_sensor import GasSensorPlugin, decode_frame, UNITS, MAGIC
import json
def packet(extras=()):
    rows=[dict(name=k,unit=v,value="0",alarmStatus="0",magnification="10") for k,v in UNITS.items()]+list(extras)
    b=json.dumps(rows).encode()
    return MAGIC+len(b).to_bytes(2,"big")+b
class EnvironmentTests(unittest.TestCase):
    def test_unavailable_not_zero(self):
        s=decode_frame(packet())
        self.assertIsNone(s["temperature_c"])
        self.assertIsNone(s["humidity_pct"])
        self.assertIsNone(s["pressure_pa"])
        self.assertIsNone(s["instrument_fault"])
    def test_verified_extension_only(self):
        row={"name":"fixture_T","unit":"C","value":"27.7"}
        with self.assertRaises(ValueError):decode_frame(packet([row]))
        m={"temperature_c":{"name":"fixture_T","unit":"C"}}
        self.assertEqual(27.7,decode_frame(packet([row]),m)["temperature_c"])
        self.assertIsNone(decode_frame(packet(),m)["temperature_c"])
    def test_no_fake_alarm_meaning(self):
        s=decode_frame(packet())
        self.assertFalse(s["alarm_semantics_verified"])
        self.assertIsNone(s["alarm_active"])
    def test_stale_info_clears_extensions(self):
        c=GasSensorPlugin(None,"test",{})
        self.assertIsNone(c.dispatch("info",{})["temperature_c"])
