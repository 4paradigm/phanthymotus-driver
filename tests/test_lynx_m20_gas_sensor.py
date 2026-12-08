import json, sys, unittest, socket, threading, time, types
from pathlib import Path
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from gas_sensor import GasSensorPlugin, decode_frame, UNITS, MAGIC

def packet(rows=None):
    if rows is None:
        rows=[dict(name=k,unit=v,value="20.91" if k=="O2" else "0",alarmStatus="0",magnification="10") for k,v in UNITS.items()]
    data=json.dumps(rows).encode()
    return MAGIC+len(data).to_bytes(2,"big")+data

class Tests(unittest.TestCase):
    def test_decode(self):
        result=decode_frame(packet())
        self.assertEqual(result["o2"],20.91)
        self.assertEqual(result["co2_alarm"],"0")
        self.assertEqual(result["ex_unit"],"%LEL")
    def test_bad_header_and_length(self):
        for value in [b"",b"bad!"+packet()[4:],packet()[:-1]]:
            with self.assertRaises(ValueError): decode_frame(value)
    def test_duplicate_invalid_units_nonfinite(self):
        for change in [dict(name="H2S"),dict(unit="bad"),dict(value="NaN")]:
            rows=json.loads(packet()[6:]);rows[0].update(change)
            with self.assertRaises(ValueError): decode_frame(packet(rows))
    def test_disabled_no_socket(self):
        from unittest.mock import patch
        card=GasSensorPlugin(None,"test",{})
        with patch("gas_sensor.socket.socket") as s:
            self.assertEqual("error",card.dispatch("start",{})["state"])
            s.assert_not_called()
        self.assertIsNone(card.dispatch("info",{})["co"])
    def test_stale_no_fake_value(self):
        card=GasSensorPlugin(None,"test",{})
        card.sample=decode_frame(packet())
        card.received_mono=time.monotonic()-4
        self.assertFalse(card.dispatch("info",{})["fresh"])
        self.assertIsNone(card.dispatch("info",{})["o2"])
    def test_contract(self):
        card=GasSensorPlugin(None,"test",{})
        self.assertEqual(card.get_tool()["topic_out"],card.dispatch("info",{})["topic_out"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])

class IntegrationTests(unittest.TestCase):
    def test_registration_and_image(self):
        self.assertIn("plugins.append(GasSensorPlugin(", (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn("name: gas_sensor,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("gas_sensor.py", (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("gas_sensor:", (DRIVER/"config.yaml").read_text(encoding="utf-8"))


class RelayTests(unittest.TestCase):
    def test_receive_lifecycle(self):
        from unittest.mock import patch, Mock
        fake=Mock()
        fake.recv.side_effect=[packet(),socket.timeout(),OSError("closed")]
        fake_string=type("String",(),{"data":""})
        std=types.ModuleType("std_msgs")
        stdmsg=types.ModuleType("std_msgs.msg");stdmsg.String=fake_string;std.msg=stdmsg
        nodes=Mock()
        card=GasSensorPlugin(nodes,"test",{"allow_exclusive_registration":True})
        with patch.dict(sys.modules,{"std_msgs":std,"std_msgs.msg":stdmsg}),patch("gas_sensor.socket.socket",return_value=fake):
            card.dispatch("start",{})
            card.worker.join(1)
            self.assertFalse(card.worker.is_alive())
            fake.connect.assert_called_once_with(("127.0.0.1",8686))
            fake.send.assert_called_once_with(b"read")
            published=[json.loads(c.args[0].data) for c in card.publisher.publish.call_args_list]
            self.assertTrue(any(p["fresh"] and p["o2"]==20.91 for p in published))
            self.assertIsNone(card.dispatch("info",{})["o2"])
            self.assertEqual("idle",card.dispatch("stop",{})["state"])
            fake.close.assert_called()

if __name__=="__main__": unittest.main()
