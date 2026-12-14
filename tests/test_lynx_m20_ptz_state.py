import sys,unittest,ssl,threading
from pathlib import Path
from unittest.mock import Mock, patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from ptz_state import build,parse_status,PTZState
from hikvision_client import Client
RAW=b"<PTZStatus><AbsoluteHigh><azimuth>30</azimuth><elevation>4</elevation><absoluteZoom>10</absoluteZoom></AbsoluteHigh></PTZStatus>"
class StateTest(unittest.TestCase):
    def test_info_preserves_querycard_unconfirmed_stop(self):
        from optional_query import QueryCard
        card=PTZState({"enabled":True,"channel_id":1},publish=Mock())
        card._needs_drain=True
        expected={"state":"error","stream_state":"stop_unconfirmed","available":False}
        with patch.object(QueryCard,"info",return_value=expected):
            self.assertEqual(expected,card.info())

    def test_image_contains_status_and_single_querycard_provider(self):
        import yaml
        lines=(DRIVER/"Dockerfile").read_text(encoding="utf-8").splitlines()
        copied={name for line in lines if line.startswith("COPY ") for name in line.split()[1:-1]}
        self.assertTrue({"ptz_state.py","optional_query.py","hikvision_client.py"}<=copied)
        cfg=yaml.safe_load((DRIVER/"config.yaml").read_text(encoding="utf-8"))["ptz_state"]
        self.assertEqual(1,cfg["frequency_hz"])
        self.assertFalse(cfg["enabled"])
        self.assertNotIn("class QueryCard",(DRIVER/"ptz_state.py").read_text(encoding="utf-8"))

    def setUp(self):
        publisher=patch("optional_query.json_publisher",return_value=lambda sample:None)
        publisher.start()
        self.addCleanup(publisher.stop)

    def test_stream_lifecycle_has_topic_and_clears_failed_sample(self):
        from common.vendor_runtime import DriverBundle
        samples=[]
        received=threading.Event()
        def publish(sample):
            samples.append(sample)
            received.set()
        client=Mock();client.request.return_value=RAW
        with patch("optional_query.json_publisher",return_value=publish):
            card=build(None,"test",{"enabled":True,"channel_id":1,"frequency_hz":10})
        card.client=client
        idle_info=card.dispatch("info",{})
        self.assertEqual("idle",idle_info["stream_state"])
        self.assertEqual([{"topic":"/test/lynx_m20/ptz_state","format":"data/json"}],idle_info["topic_out"])
        client.request.assert_not_called()
        bundle=DriverBundle([card])
        self.addCleanup(bundle.stop_all)
        bundle.start_all()
        self.assertFalse(received.wait(.05))
        client.request.assert_not_called()
        self.assertEqual([{"topic":"/test/lynx_m20/ptz_state","format":"data/json"}],card.get_tool()["topic_out"])
        self.assertEqual("running",card.dispatch("start",{})["state"])
        self.assertTrue(received.wait(1))
        self.assertEqual("fresh",samples[-1]["data_status"])
        self.assertEqual(30,samples[-1]["raw_azimuth"])
        self.assertIsNone(samples[-1]["pan_deg"])
        client.request.side_effect=OSError("source disconnected")
        received.clear()
        self.assertTrue(received.wait(1))
        self.assertEqual("unavailable",samples[-1]["data_status"])
        self.assertIsNone(samples[-1]["raw_azimuth"])
        self.assertIsNone(samples[-1]["raw_status"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
        before=len(samples)
        received.clear()
        self.assertFalse(received.wait(.2))
        self.assertEqual(before,len(samples))
        client.request.side_effect=None
        self.assertEqual("fresh",card.dispatch("query",{})["data_status"])
        self.assertEqual("running",card.dispatch("start",{})["state"])
        self.assertTrue(received.wait(1))
        self.assertTrue(card.dispatch("info",{})["running"])
        self.assertTrue(all(call.args==("/ISAPI/PTZCtrl/channels/1/status",) and not call.kwargs
                            for call in client.request.call_args_list))

    def test_raw_only(self):
        s=parse_status(RAW)
        self.assertEqual({"azimuth":30.,"elevation":4.,"absoluteZoom":10.},s["raw_status"])
        self.assertIsNone(s["pan_deg"])
        self.assertIsNone(s["moving"])
    def test_query_read_only(self):
        c=Mock();c.request.return_value=RAW
        p=PTZState({"enabled":True,"channel_id":1},c)
        self.assertEqual("ptz_state",p.PREFIX)
        self.assertEqual("sensor",p.get_tool()["type"])
        self.assertEqual("ptz_state",p.get_tool()["name"])
        self.assertEqual("fresh",p.dispatch("query",{})["data_status"])
        c.request.assert_called_once_with("/ISAPI/PTZCtrl/channels/1/status")
        c.request.side_effect=OSError()
        self.assertEqual("idle",p.dispatch("info",{})["stream_state"])
        c.request.assert_called_once()
    def test_error_and_duplicate_fields(self):
        for raw in (b"<bad",b"<ResponseStatus/>",b"<PTZStatus><azimuth>1</azimuth></PTZStatus>",
                    b"<PTZStatus><azimuth>1</azimuth><azimuth>2</azimuth></PTZStatus>"):
            with self.assertRaises(ValueError):parse_status(raw)
    def test_disabled_no_network(self):
        c=Mock();p=PTZState({},c)
        self.assertEqual("error",p.dispatch("query",{})["state"])
        c.request.assert_not_called()
    def test_https_uses_mounted_device_certificate(self):
        cfg={"host":"10.21.31.64", "scheme":"https",
             "credential_file":"/run/secrets/m20_hikvision.json",
             "tls_server_name":"f74c63dd8978f53f1d0e7766cc6c7a5d",
             "tls_ca_file":"/run/secrets/m20_hikvision_device_cert.pem"}
        response=Mock();response.read.return_value=b"<PTZStatus/>"
        response.headers.get.return_value="application/xml"
        response.__enter__=Mock(return_value=response)
        response.__exit__=Mock(return_value=False)
        opener=Mock();opener.open.return_value=response
        context=ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        with patch("hikvision_client.credentials_from_config",return_value=("u","p")), \
             patch("hikvision_client.ssl.create_default_context",return_value=context) as create_context, \
             patch("hikvision_client.urllib.request.build_opener",return_value=opener) as build_opener:
            self.assertEqual(b"<PTZStatus/>",Client(cfg).request("/ISAPI/PTZCtrl/channels/1/status"))
        create_context.assert_called_once_with(cafile="/run/secrets/m20_hikvision_device_cert.pem")
        self.assertTrue(context.check_hostname)
        self.assertEqual(ssl.CERT_REQUIRED,context.verify_mode)
        self.assertTrue(any(type(handler).__name__=="DeviceHTTPSHandler" for handler in build_opener.call_args.args))
    def test_https_rejects_missing_or_unmounted_certificate(self):
        cfg={"host":"10.21.31.64", "scheme":"https",
             "credential_file":"/run/secrets/m20_hikvision.json",
             "tls_server_name":"f74c63dd8978f53f1d0e7766cc6c7a5d"}
        for value in (None,"relative.crt","/tmp/cert.crt"):
            with self.subTest(value=value):
                if value is None: cfg.pop("tls_ca_file",None)
                else: cfg["tls_ca_file"]=value
                with patch("hikvision_client.credentials_from_config",return_value=("u","p")), \
                     self.assertRaises(ValueError):
                    Client(cfg).request("/ISAPI/PTZCtrl/channels/1/status")
