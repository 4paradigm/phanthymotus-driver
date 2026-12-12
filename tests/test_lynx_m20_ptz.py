import sys,unittest,threading,time
from pathlib import Path
from unittest.mock import Mock,patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from ptz import PTZControl, build, response_ok
OK=b"<ResponseStatus><statusCode>1</statusCode><subStatusCode>ok</subStatusCode></ResponseStatus>"
CAP=b'<PTZAbsoluteEx><azimuth min="0" max="360"/><elevation min="-20" max="90"/><absoluteZoom min="1" max="20"/></PTZAbsoluteEx>'
POS=b"<PTZAbsoluteEx><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></PTZAbsoluteEx>"
def cfg():
    return {"enabled":True,"allow_control":True,"exclusive_control_verified":True,"momentary_verified":True,
            "absolute_stop_verified":True,"channel_id":1,"speed_limit":10,"absolute_limits":{"azimuth":[0,30],"elevation":[0,20],"absoluteZoom":[1,5]}}

class CardTest(unittest.TestCase):
    def test_enabled_control_registers_independent_feedback(self):
        import device
        from types import SimpleNamespace
        from common.vendor_runtime import DriverBundle
        nodes=SimpleNamespace(is_pro=True,streams={},rtsp_streams={},motion_event_topic="/test/events")
        config={"model_variant":"pro","host_health":{"enabled":False},"network_status":{"enabled":False},"ptz":cfg()}
        with patch.dict("os.environ",{},clear=True),patch.object(device,"M20Nodes",return_value=nodes):
            bundle=DriverBundle(device.build_plugins(config,"test",None))
        names={tool["name"] for tool in bundle.get_all_tools()}
        self.assertTrue({"ptz","ptz_state"}<=names)
    def test_stopmotion_interrupts_active_pulse_before_deadline(self):
        entered=threading.Event()
        zero=threading.Event()
        client=Mock()
        def request(path,**kwargs):
            if path.endswith("/momentary"):
                entered.set()
            if path.endswith("/continuous"):
                zero.set()
            return OK
        client.request.side_effect=request
        card=PTZControl(cfg(),client)
        result=[]
        worker=threading.Thread(target=lambda:result.append(card.dispatch("move",{"pan":1,"duration_ms":1000,"confirm":True})))
        worker.start()
        self.assertTrue(entered.wait(1))
        begun=time.monotonic()
        stopped=card.dispatch("stopmotion",{})
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertTrue(zero.is_set())
        self.assertLess(time.monotonic()-begun,.5)
        self.assertTrue(stopped["stop_acknowledged"])
        self.assertEqual("accepted",result[0]["state"])
    def test_stopmotion_interrupts_absolute_feedback_poll(self):
        entered=threading.Event()
        client=Mock()
        def request(path,**kwargs):
            if path.endswith("/absoluteEx/capabilities"):
                return CAP
            if path.endswith("/absoluteEx") and kwargs.get("method")=="PUT":
                entered.set()
                return OK
            if path.endswith("/absoluteEx"):
                return b"<PTZAbsoluteEx><azimuth>0</azimuth><elevation>0</elevation><absoluteZoom>1</absoluteZoom></PTZAbsoluteEx>"
            return OK
        client.request.side_effect=request
        card=PTZControl(cfg(),client)
        result=[]
        worker=threading.Thread(target=lambda:result.append(card.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})))
        worker.start()
        self.assertTrue(entered.wait(1))
        begun=time.monotonic()
        stopped=card.dispatch("stopmotion",{})
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertLess(time.monotonic()-begun,.5)
        self.assertTrue(stopped["stop_acknowledged"])
        self.assertEqual("error",result[0]["state"])
    def test_actuator_registration(self):
        self.assertEqual("actuator",build(None,"test",{}).get_tool()["type"])
        self.assertNotIn("name: ptz,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
    def test_default_and_invalid_no_writes(self):
        client=Mock()
        p=PTZControl({},client)
        self.assertEqual("error",p.dispatch("move",{"pan":5,"confirm":True})["state"])
        p=PTZControl(cfg(),client)
        for args in ({"pan":11,"confirm":True},{"pan":float("nan"),"confirm":True},{"pan":2},{"pan":2,"duration_ms":5000,"confirm":True}):
            self.assertEqual("error",p.dispatch("move",args)["state"])
        client.request.assert_not_called()
    def test_bounded_move_and_zero_stop(self):
        client=Mock();client.request.return_value=OK
        p=PTZControl(cfg(),client)
        with patch("ptz.time.sleep"):
            r=p.dispatch("move",{"pan":5,"duration_ms":100,"confirm":True})
        self.assertFalse(r["physical_confirmed"])
        self.assertEqual("accepted",r["state"])
        calls=client.request.call_args_list
        self.assertTrue(calls[0].args[0].endswith("/momentary"))
        self.assertIn(b"<duration>100</duration>",calls[0].kwargs["data"])
        self.assertTrue(calls[-1].args[0].endswith("/continuous"))
        self.assertIn(b"<pan>0</pan>",calls[-1].kwargs["data"])
    def test_failed_stop_latches(self):
        client=Mock();client.request.side_effect=[OK,OSError()]
        p=PTZControl(cfg(),client)
        with patch("ptz.time.sleep"):
            r=p.dispatch("move",{"pan":1,"confirm":True})
        self.assertEqual("error",r["state"])
        self.assertTrue(p.stop_unconfirmed)
        self.assertEqual("error",p.dispatch("move",{"pan":1,"confirm":True})["state"])
        self.assertEqual(2,client.request.call_count)
    def test_absolute_rejects_outside_installation_range(self):
        c=Mock();p=PTZControl(cfg(),c)
        self.assertEqual("error",p.dispatch("move_to",{"pan":31,"tilt":5,"zoom":2,"confirm":True})["state"])
        c.request.assert_not_called()
    def test_absolute_feedback(self):
        c=Mock();c.request.side_effect=[CAP,OK,POS,OK]
        p=PTZControl(cfg(),c)
        r=p.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})
        self.assertTrue(r["feedback_confirmed"])
        self.assertFalse(r["physical_confirmed"])
        self.assertEqual("accepted",r["state"])
    def test_reject_error_response(self):
        for xml in (b"<ResponseStatus><statusCode>4</statusCode></ResponseStatus>",b"<broken",b"<PTZStatus/>"):
            with self.assertRaises(ValueError):response_ok(xml)
