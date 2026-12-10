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

class DeploymentTests(unittest.TestCase):
    def test_deployment_authorization_and_fail_closed(self):
        import os
        from unittest.mock import patch
        for env, yaml_allowed, expected in [
            (None, False, False), (None, True, True),
            ("true", False, True), ("false", True, False),
            ("typo", True, False), ("", True, False),
        ]:
            with self.subTest(env=env, yaml_allowed=yaml_allowed):
                cfg={"allow_exclusive_registration":yaml_allowed}
                with patch.dict(os.environ, {}, clear=True):
                    if env is not None:
                        os.environ["M20_GAS_RELAY_EXCLUSIVE"]=env
                    card=GasSensorPlugin(None,"test",cfg)
                self.assertIs(card.dispatch("query",{})["exclusive_registration_authorized"],expected)
                self.assertIs(cfg["allow_exclusive_registration"],yaml_allowed)
                if not expected:
                    with patch("gas_sensor.socket.socket") as sock:
                        result=card.dispatch("start",{"allow_exclusive_registration":True})
                        self.assertEqual("error",result["state"])
                        sock.assert_not_called()

    def test_authorized_deployment_starts_relay(self):
        import os
        from unittest.mock import patch, Mock
        fake=Mock()
        fake.recv.side_effect=[packet(),OSError("closed")]
        std=types.ModuleType("std_msgs")
        msg=types.ModuleType("std_msgs.msg")
        msg.String=type("String",(),{"data":""})
        std.msg=msg
        with patch.dict(os.environ,{"M20_GAS_RELAY_EXCLUSIVE":"true"}):
            card=GasSensorPlugin(Mock(),"test",{"allow_exclusive_registration":False})
        with patch.dict(sys.modules,{"std_msgs":std,"std_msgs.msg":msg}),patch("gas_sensor.socket.socket",return_value=fake):
            card.start()
            fake.send.assert_not_called()
            card.dispatch("start",{})
            card.worker.join(1)
            fake.send.assert_called_once_with(b"read")
            self.assertTrue(any(json.loads(c.args[0].data)["fresh"] for c in card.publisher.publish.call_args_list))
            self.assertEqual("idle",card.dispatch("stop",{})["state"])

    def test_required_gases_cannot_be_replaced_by_extension(self):
        rows=json.loads(packet()[6:])
        rows.pop()
        rows.append({"name":"fixture_T","unit":"C","value":"27.7"})
        with self.assertRaises(ValueError):
            decode_frame(packet(rows), {"temperature_c":{"name":"fixture_T","unit":"C"}})

    def test_prefix_and_query(self):
        card=GasSensorPlugin(None,"test",{})
        self.assertEqual("gas_sensor",type(card).PREFIX)
        self.assertEqual(card.get_tool()["name"],card.PREFIX)
        self.assertFalse(card.dispatch("query",{})["fresh"])

    def test_registration_defaults_and_model_variant(self):
        import importlib.util, os
        from unittest.mock import patch
        from common.vendor_runtime import DriverBundle, load_config
        spec=importlib.util.spec_from_file_location("gas_test_device",DRIVER/"device.py")
        device=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(device)
        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER/"config.yaml")}):
            config=load_config(str(DRIVER/"main.py"))
        self.assertIs(config["gas_sensor"]["enabled"],True)
        self.assertIs(config["gas_sensor"]["allow_exclusive_registration"],False)
        def make_nodes(cfg, namespace, ros2):
            pro=cfg.get("model_variant")=="pro"
            streams={"odometry":{"robot_topic":"/ODOM","topic":"/test/odom","format":"data/odometry"}} if pro else {}
            return types.SimpleNamespace(is_pro=pro,streams=streams,rtsp_streams={},motion_event_topic="/test/events")
        for mode, expected_gas, extra in [("pro",True,None),("pro",True,config["gas_sensor"]),("standard",True,{}),("pro",False,{"enabled":False})]:
            cfg={**config}
            if extra is not None: cfg["gas_sensor"]=extra
            else: cfg.pop("gas_sensor",None)
            with patch.dict(os.environ,{"M20_MODEL_VARIANT":mode}),patch.object(device,"M20Nodes",side_effect=make_nodes):
                bundle=DriverBundle(device.build_plugins(cfg,"test",None))
            names={t["name"] for t in bundle.get_all_tools()}
            self.assertEqual(expected_gas,"gas_sensor" in names)
            self.assertEqual(mode=="pro","navigation" in names)
            self.assertEqual(mode=="pro","odometry" in names)

if __name__=="__main__": unittest.main()
