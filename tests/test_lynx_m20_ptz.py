import sys,unittest,threading,time
from pathlib import Path
from unittest.mock import Mock,patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from ptz import PTZControl, build, parse_status, response_ok
OK=b"<ResponseStatus><statusCode>1</statusCode><subStatusCode>ok</subStatusCode></ResponseStatus>"
STATUS=b"<PTZStatus><AbsoluteHigh><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></AbsoluteHigh></PTZStatus>"
CAP=b'<PTZAbsoluteEx><azimuth min="0" max="360"/><elevation min="-20" max="90"/><absoluteZoom min="1" max="20"/></PTZAbsoluteEx>'
POS=b"<PTZAbsoluteEx><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></PTZAbsoluteEx>"
def cfg():
    return {"enabled":True,"allow_control":True,"exclusive_control_verified":True,"momentary_verified":True,
            "installation_clearance_verified":True,
            "absolute_stop_verified":True,"channel_id":1,"speed_limit":10,"absolute_limits":{"azimuth":[0,30],"elevation":[0,20],"absoluteZoom":[1,5]}}

class CardTest(unittest.TestCase):
    def test_idle_lifecycle_does_not_write_even_when_authorized(self):
        client=Mock()
        card=PTZControl(cfg(),client)
        self.assertEqual("ready",card.dispatch("start",{})["state"])
        self.assertEqual("ready",card.dispatch("info",{})["state"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
        client.request.assert_not_called()

    def test_installation_and_timeout_guards_precede_device_io(self):
        for changes in ({"installation_clearance_verified":False},{"request_timeout_s":True},
                        {"request_timeout_s":5},{"speed_limit":True}):
            client=Mock()
            card=PTZControl({**cfg(),**changes},client)
            self.assertEqual("error",card.dispatch("move",{"pan":1,"confirm":True})["state"])
            client.request.assert_not_called()
        for args in ({"pan":True,"confirm":True},{"zoom":1,"pan":2,"confirm":True}):
            client=Mock()
            card=PTZControl(cfg(),client)
            action="zoom" if "zoom" in args else "move"
            self.assertEqual("error",card.dispatch(action,args)["state"])
            client.request.assert_not_called()

    def test_busy_command_is_rejected_and_stop_interrupts_owner(self):
        entered=threading.Event()
        client=Mock()
        def request(path,**kwargs):
            if path.endswith("/status"):
                return STATUS
            if path.endswith("/momentary"):
                entered.set()
            return OK
        client.request.side_effect=request
        card=PTZControl(cfg(),client)
        worker=threading.Thread(target=lambda:card.dispatch("move",{"pan":1,"duration_ms":1000,"confirm":True}))
        worker.start()
        self.assertTrue(entered.wait(1))
        self.assertEqual("error",card.dispatch("zoom",{"zoom":1,"confirm":True})["state"])
        card.stop()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        writes=[c for c in client.request.call_args_list if c.args[0].endswith("/momentary")]
        self.assertEqual(1,len(writes))

    def test_write_timeout_still_attempts_zero_and_stop_failure_latches(self):
        client=Mock()
        client.request.side_effect=[STATUS,TimeoutError(),OSError()]
        card=PTZControl(cfg(),client)
        result=card.dispatch("move",{"pan":1,"confirm":True})
        self.assertEqual("error",result["state"])
        self.assertTrue(card.stop_unconfirmed)
        self.assertTrue(client.request.call_args_list[-1].args[0].endswith("/continuous"))
        self.assertTrue(all(c.kwargs["timeout"]==.5 for c in client.request.call_args_list))
        client.request.side_effect=None
        client.request.return_value=OK
        self.assertEqual("idle",card.dispatch("stopmotion",{})["state"])
        self.assertFalse(card.stop_unconfirmed)

    def test_absolute_invalid_limit_and_duplicate_device_fields_fail_closed(self):
        for limits in ({"azimuth":[10,10]},{"azimuth":[30,0]},{"azimuth":[False,30]}):
            client=Mock()
            card=PTZControl({**cfg(),"absolute_limits":limits},client)
            self.assertEqual("error",card.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})["state"])
            client.request.assert_not_called()
        client=Mock()
        client.request.return_value=CAP.replace(b"</PTZAbsoluteEx>",b'<azimuth min="0" max="360"/></PTZAbsoluteEx>')
        card=PTZControl(cfg(),client)
        self.assertEqual("error",card.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})["state"])
        self.assertTrue(all(c.kwargs.get("method","GET")=="GET" for c in client.request.call_args_list))

    def test_absolute_deadline_expiry_does_not_claim_target(self):
        client=Mock()
        client.request.side_effect=[STATUS,CAP,OK,OK]
        card=PTZControl(cfg(),client)
        with patch("ptz.time.monotonic",side_effect=[0,0,3]):
            result=card.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})
        self.assertEqual("error",result["state"])
        self.assertFalse(result["feedback_confirmed"])
        self.assertTrue(result["stop_acknowledged"])

    def test_enabled_control_registers_independent_feedback(self):
        import device
        from types import SimpleNamespace
        from common.vendor_runtime import DriverBundle
        nodes=SimpleNamespace(is_pro=True,streams={},rtsp_streams={},motion_event_topic="/test/events",
                              state_output=[{"topic":"/test/lynx_m20/state","format":"data/json"}])
        config={"model_variant":"pro","battery":{"enabled":False},"ptz":cfg()}
        nodes.core=Mock()
        nodes.robot=Mock()
        nodes.close=Mock()
        nodes.core_bridge=Mock()
        ros2=SimpleNamespace(executor_robot=Mock())
        with patch.dict("os.environ",{},clear=True),patch.object(device,"M20Nodes",return_value=nodes), \
             patch.dict("sys.modules", {"std_msgs.msg": SimpleNamespace(String=type("String", (), {}))}):
            bundle=DriverBundle(device.build_plugins(config,"test",ros2))
        names={tool["name"] for tool in bundle.get_all_tools()}
        self.assertIn("ptz",names)
        self.assertIn("ptz_state",names)
        state_tool = next(tool for tool in bundle.get_all_tools() if tool["name"] == "ptz_state")
        self.assertTrue(state_tool["inputSchema"]["x-internal"])
    def test_stopmotion_interrupts_active_pulse_before_deadline(self):
        entered=threading.Event()
        zero=threading.Event()
        client=Mock()
        def request(path,**kwargs):
            if path.endswith("/status"):
                return STATUS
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
        self.assertEqual("error",result[0]["state"])
        self.assertTrue(result[0]["interrupted"])
    def test_stopmotion_interrupts_absolute_feedback_poll(self):
        entered=threading.Event()
        client=Mock()
        def request(path,**kwargs):
            if path.endswith("/status"):
                return STATUS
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
        copies={name for line in (DRIVER/"Dockerfile").read_text(encoding="utf-8").splitlines()
                if line.startswith("COPY ") for name in line.split()[1:-1]}
        self.assertIn("ptz.py",copies)
        self.assertNotIn("ptz_state.py",copies)
        self.assertNotIn("optional_query.py",copies)
        self.assertEqual("actuator",build(None,"test",{}).get_tool()["type"])
        self.assertIn("name: ptz", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
    def test_default_and_invalid_no_writes(self):
        client=Mock()
        p=PTZControl({},client)
        self.assertEqual("error",p.dispatch("move",{"pan":5,"confirm":True})["state"])
        p=PTZControl(cfg(),client)
        for args in ({"pan":11,"confirm":True},{"pan":float("nan"),"confirm":True},{"pan":2},{"pan":2,"duration_ms":5000,"confirm":True}):
            self.assertEqual("error",p.dispatch("move",args)["state"])
        client.request.assert_not_called()
    def test_bounded_move_and_zero_stop(self):
        client=Mock();client.request.side_effect=[STATUS,OK,OK]
        p=PTZControl(cfg(),client)
        with patch("ptz.time.sleep"):
            r=p.dispatch("move",{"pan":5,"duration_ms":100,"confirm":True})
        self.assertFalse(r["physical_confirmed"])
        self.assertEqual("accepted",r["state"])
        calls=client.request.call_args_list
        self.assertTrue(calls[0].args[0].endswith("/status"))
        self.assertTrue(calls[1].args[0].endswith("/momentary"))
        self.assertIn(b"<duration>100</duration>",calls[1].kwargs["data"])
        self.assertTrue(calls[-1].args[0].endswith("/continuous"))
        self.assertIn(b"<pan>0</pan>",calls[-1].kwargs["data"])
    def test_failed_stop_latches(self):
        client=Mock();client.request.side_effect=[STATUS,OK,OSError()]
        p=PTZControl(cfg(),client)
        with patch("ptz.time.sleep"):
            r=p.dispatch("move",{"pan":1,"confirm":True})
        self.assertEqual("error",r["state"])
        self.assertTrue(p.stop_unconfirmed)
        self.assertEqual("error",p.dispatch("move",{"pan":1,"confirm":True})["state"])
        self.assertEqual(3,client.request.call_count)
    def test_absolute_rejects_outside_installation_range(self):
        c=Mock();p=PTZControl(cfg(),c)
        self.assertEqual("error",p.dispatch("move_to",{"pan":31,"tilt":5,"zoom":2,"confirm":True})["state"])
        c.request.assert_not_called()
    def test_absolute_feedback(self):
        c=Mock();c.request.side_effect=[STATUS,CAP,OK,POS,OK]
        p=PTZControl(cfg(),c)
        r=p.dispatch("move_to",{"pan":10,"tilt":5,"zoom":2,"confirm":True})
        self.assertTrue(r["feedback_confirmed"])
        self.assertFalse(r["physical_confirmed"])
        self.assertEqual("accepted",r["state"])
    def test_reject_error_response(self):
        for xml in (b"<ResponseStatus><statusCode>4</statusCode></ResponseStatus>",b"<broken",b"<PTZStatus/>"):
            with self.assertRaises(ValueError):response_ok(xml)

    def test_status_feedback_is_required_before_control(self):
        client=Mock()
        client.request.side_effect=OSError("status unavailable")
        card=PTZControl(cfg(),client)
        result=card.dispatch("move",{"pan":1,"confirm":True})
        self.assertEqual("error",result["state"])
        self.assertEqual(1,client.request.call_count)
        self.assertTrue(client.request.call_args.args[0].endswith("/status"))

    def test_status_parser_rejects_incomplete_or_duplicate_feedback(self):
        for raw in (b"<PTZStatus/>",
                    b"<PTZStatus><azimuth>1</azimuth><elevation>2</elevation><absoluteZoom>3</absoluteZoom><absoluteZoom>4</absoluteZoom></PTZStatus>"):
            with self.assertRaises(ValueError):
                parse_status(raw)

    def test_status_query_returns_structured_feedback_without_faking_units(self):
        client = Mock()
        client.request.return_value = b"<PTZStatus><AbsoluteHigh><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></AbsoluteHigh></PTZStatus>"
        result = PTZControl({**cfg(), "angle_units_verified": False}, client).dispatch("query", {})
        self.assertTrue(result["feedback_valid"])
        self.assertEqual({"azimuth": 10.0, "elevation": 5.0, "absoluteZoom": 2.0}, result["raw_status"])
        self.assertIsNone(result["pan_deg"])
        self.assertIsNone(result["tilt_deg"])
        self.assertIsNone(result["zoom_ratio"])
        self.assertIsNone(result["focal_length_mm"])
        self.assertIsNone(result["moving"])
        self.assertIn("received_at", result)

    def test_status_query_uses_only_explicitly_verified_conversions(self):
        client = Mock()
        client.request.return_value = b"<PTZStatus><AbsoluteHigh><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom><focalLen>20.0</focalLen><isMoving>false</isMoving></AbsoluteHigh></PTZStatus>"
        config = {
            **cfg(),
            "angle_units_verified": True,
            "angle_scale_deg_per_unit": 1.0,
            "zoom_ratio_verified": True,
            "zoom_ratio_map": {"native_min": 1, "native_max": 5, "ratio_min": 1, "ratio_max": 4},
        }
        result = PTZControl(config, client).dispatch("status", {})
        self.assertEqual(10.0, result["pan_deg"])
        self.assertEqual(5.0, result["tilt_deg"])
        self.assertEqual(20.0, result["focal_length_mm"])
        self.assertEqual(1.75, result["zoom_ratio"])
        self.assertFalse(result["moving"])
        self.assertTrue(result["units_verified"])

    def test_move_to_missing_axis_preserves_real_feedback(self):
        client = Mock()
        pos = b"<PTZAbsoluteEx><azimuth>20</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></PTZAbsoluteEx>"
        client.request.side_effect = [STATUS, CAP, OK, pos, OK]
        result = PTZControl(cfg(), client).dispatch("move_to", {"pan": 20, "confirm": True})
        self.assertEqual("accepted", result["state"])
        absolute_write = next(call for call in client.request.call_args_list if call.args[0].endswith("/absoluteEx") and call.kwargs.get("method") == "PUT")
        self.assertIn(b"<azimuth>20.0</azimuth>", absolute_write.kwargs["data"])
        self.assertIn(b"<elevation>5.0</elevation>", absolute_write.kwargs["data"])
        self.assertIn(b"<absoluteZoom>2.0</absoluteZoom>", absolute_write.kwargs["data"])

    def test_verified_step_mode_maps_one_ui_step_to_half_degree_target_delta(self):
        client = Mock()
        pos = b"<PTZAbsoluteEx><azimuth>10.5</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></PTZAbsoluteEx>"
        client.request.side_effect = [STATUS, CAP, OK, pos, OK]
        config = {
            **cfg(),
            "angle_units_verified": True,
            "angle_scale_deg_per_unit": 1.0,
            "absolute_step_verified": True,
            "step_degrees": 0.5,
            "active_axes": ["pan", "tilt"],
        }
        result = PTZControl(config, client).dispatch("move", {"pan": 1, "tilt": 0, "confirm": True, "stream": True})
        self.assertEqual("accepted", result["state"])
        absolute_write = next(call for call in client.request.call_args_list if call.args[0].endswith("/absoluteEx") and call.kwargs.get("method") == "PUT")
        self.assertIn(b"<azimuth>10.5</azimuth>", absolute_write.kwargs["data"])
        self.assertIn(b"<elevation>5.0</elevation>", absolute_write.kwargs["data"])

    def test_ptz_schema_exposes_existing_dashboard_contract_and_internal_query(self):
        card = PTZControl({**cfg(), "active_axes": ["pan"], "speed_limit": 3})
        tools = card.get_tools()
        self.assertEqual(["ptz", "ptz_state"], [item["name"] for item in tools])
        ptz_schema = tools[0]["inputSchema"]
        self.assertEqual("云台控制", ptz_schema["title"])
        self.assertEqual(3, ptz_schema["x-ptz-pad"]["speedMax"])
        self.assertEqual(["pan"], ptz_schema["x-ptz-pad"]["activeAxes"])
        self.assertIn("status", ptz_schema["properties"]["action"]["enum"])
        self.assertTrue(tools[1]["inputSchema"]["x-internal"])
