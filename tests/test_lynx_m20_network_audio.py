import sys, time, unittest
from unittest.mock import Mock
from deep_robotics.lynx_m20.hikvision_audio import AudioSession, ulaw_to_pcm

class FakeTransport:
    def __init__(self):
        self.opens=self.closes=0
    def open(self, cancelled=None): self.opens+=1
    def close(self): self.closes+=1
    def receive(self, stop, emit):
        while not stop.wait(.005): emit(bytes([255])*160)

def wait(predicate):
    until=time.monotonic()+2
    while time.monotonic()<until:
        if predicate(): return True
        time.sleep(.005)
    return False

class NetworkAudioTests(unittest.TestCase):
    def test_worker_timeout_does_not_claim_channel_release(self):
        import threading
        worker = Mock()
        worker.is_alive.return_value = True
        transport = FakeTransport()
        audio = AudioSession(transport)
        audio._worker = (worker, threading.Event())
        result = audio.stop()
        self.assertEqual(("error", "worker_stop_timeout"), (result["state"], result["last_error"]))
        worker.join.assert_called_once_with(20)
        self.assertEqual(0, transport.closes)

    def test_receive_timeout_exhausts_retry_budget_and_releases_session(self):
        import requests
        transport = FakeTransport()
        transport.receive = Mock(side_effect=requests.Timeout("test-only timeout"))
        audio = AudioSession(transport)
        try:
            audio.start(lambda data: None)
            self.assertTrue(wait(lambda: audio.info()["state"] == "error"))
            self.assertEqual(3, transport.receive.call_count)
            self.assertEqual(2, audio.info()["reconnect_attempts"])
            self.assertEqual("Timeout", audio.info()["last_error"])
            self.assertFalse(audio.info()["session_open"])
            self.assertEqual(1, transport.closes)
        finally:
            audio.stop()

    def test_tls_failure_is_not_retried(self):
        import requests
        transport = FakeTransport()
        transport.receive = Mock(side_effect=requests.exceptions.SSLError("test-only trust failure"))
        audio = AudioSession(transport)
        try:
            audio.start(lambda data: None)
            self.assertTrue(wait(lambda: audio.info()["state"] == "error"))
            self.assertEqual(1, transport.receive.call_count)
            self.assertEqual(0, audio.info()["reconnect_attempts"])
            self.assertEqual("SSLError", audio.info()["last_error"])
            self.assertEqual(1, transport.closes)
        finally:
            audio.stop()

    def test_receive_reconnects_and_closes_after_stop(self):
        import requests
        transport = FakeTransport()
        calls = 0

        def receive(stop, emit):
            nonlocal calls
            calls += 1
            if calls == 1:
                raise requests.ConnectionError("transient test failure")
            emit(bytes([255]) * 160)
            stop.wait(2)

        transport.receive = receive
        audio = AudioSession(transport)
        try:
            audio.start(lambda data: None)
            self.assertTrue(wait(lambda: audio.info()["frames"] == 1))
            self.assertEqual(1, audio.info()["reconnect_attempts"])
            self.assertEqual(1, transport.opens)
            self.assertEqual(0, transport.closes)
            audio.stop()
        finally:
            audio.stop()
        self.assertEqual(1, transport.closes)

    def test_stop_cancels_an_inflight_device_open_without_starting_audio(self):
        import threading
        from unittest.mock import patch
        from types import SimpleNamespace
        from deep_robotics.lynx_m20.microphone import HikvisionMicrophonePlugin

        opening, release = threading.Event(), threading.Event()
        transport = FakeTransport()

        def open_device(cancelled=None):
            transport.opens += 1
            opening.set()
            release.wait(2)

        transport.open = open_device
        transport.receive = Mock()
        audio = AudioSession(transport)
        card = HikvisionMicrophonePlugin(SimpleNamespace(core=Mock()), "test", audio)
        started, stopped = [], []
        with patch.dict(sys.modules, {"audio_msgs.msg": SimpleNamespace(AudioChunk=Mock())}):
            card.prepare_core()
            start = threading.Thread(target=lambda: started.append(card.dispatch("start", {})))
            stop = threading.Thread(target=lambda: stopped.append(card.dispatch("stop", {})))
            start.start()
            self.assertTrue(opening.wait(1))
            stop.start()
            self.assertTrue(wait(card._start_cancel.is_set))
            release.set()
            start.join(2)
            stop.join(2)
        self.assertFalse(start.is_alive() or stop.is_alive())
        self.assertEqual("idle", started[0]["state"])
        self.assertEqual("idle", stopped[0]["state"])
        self.assertEqual(1, transport.closes)
        transport.receive.assert_not_called()

    def test_codec(self):
        self.assertEqual(bytes(640),ulaw_to_pcm(bytes([255])*160))
        with self.assertRaises(ValueError): ulaw_to_pcm(b"x")

    def test_fault_releases_last_lease(self):
        t=FakeTransport()
        def fail(*args): raise OSError("test fault")
        t.receive=fail
        a=AudioSession(t)
        a.start(lambda _:None)
        self.assertTrue(wait(lambda:a.info()["state"]=="error" and t.closes==1))
        self.assertNotIn("test fault",a.info()["last_error"])

    def test_open_failure_does_not_spawn(self):
        t=FakeTransport(); t.open=Mock(side_effect=OSError("private"))
        a=AudioSession(t)
        with self.assertRaises(OSError): a.start(lambda _: None)
        self.assertEqual(0,t.closes)


class FailureTests(unittest.TestCase):
    def test_device_close_failure_still_restores_original_configuration(self):
        import xml.etree.ElementTree as ET
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport, CHANNEL
        raw=b"<TwoWayAudioChannel><audioInputType>LineIn</audioInputType></TwoWayAudioChannel>"
        transport=HikvisionTransport({})
        transport.control=Mock()
        transport.opened=True
        transport.original=raw
        def xml(method,path,data=None):
            if path.endswith("/close"):
                raise OSError("private close detail")
            return raw,ET.fromstring(raw)
        transport._xml=Mock(side_effect=xml)
        with self.assertRaises(OSError):
            transport.close()
        self.assertIsNone(transport.original)
        self.assertTrue(transport.opened)
        self.assertTrue(any(call.args[:2]==("PUT",CHANNEL) for call in transport._xml.call_args_list))
        self.assertIsNone(transport.control)
        transport._session = Mock()
        transport._xml.side_effect=lambda *args: (raw,ET.fromstring(raw))
        transport.close()
        self.assertIsNone(transport.control)

        self.assertEqual([], transport.cleanup_failures)
        transport.cleanup_failures = ["close"]
        transport.close()
        self.assertEqual([], transport.cleanup_failures)

    def test_device_cleanup_retains_both_failures_without_private_details(self):
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport
        transport=HikvisionTransport({})
        transport.control=Mock()
        transport.opened=True
        transport.original=b"<TwoWayAudioChannel/>"
        transport._xml=Mock(side_effect=OSError("private"))
        with self.assertRaisesRegex(OSError,"close.*restore") as error:
            transport.close()
        self.assertNotIn("private",str(error.exception))
        self.assertEqual(["close","restore"],transport.cleanup_failures)
        self.assertIsNotNone(transport.original)
        self.assertTrue(transport.opened)
    def test_cleanup_failure_blocks_next_start(self):
        t=FakeTransport()
        t.close=Mock(side_effect=OSError("restore failed"))
        a=AudioSession(t)
        a.start(lambda _:None)
        a.stop()
        self.assertEqual("error",a.info()["state"])
        self.assertEqual("OSError",a.info()["session_error"])
        with self.assertRaisesRegex(OSError, "cleanup unresolved"):
            a.start(lambda _: None)
        t.close.side_effect=None
        a.stop()
        self.assertIsNone(a.info()["session_error"])
        self.assertFalse(a.info()["session_open"])

        a.start(lambda _: None)
        self.assertTrue(a.info()["session_open"])
        a.stop()

    def test_stop_waits_for_failed_worker_restore_and_start_rejects_while_closing(self):
        import threading
        from concurrent.futures import ThreadPoolExecutor, TimeoutError
        entered, release = threading.Event(), threading.Event()
        transport = FakeTransport()
        transport.receive = Mock(side_effect=OSError("stream failed"))
        transport.close = lambda: (entered.set(), release.wait(3))
        audio = AudioSession(transport)
        audio.start(lambda _: None)
        with ThreadPoolExecutor(1) as pool:
            try:
                self.assertTrue(entered.wait(1))
                self.assertTrue(audio.info()["closing"])
                stopped = pool.submit(audio.stop)
                with self.assertRaises(TimeoutError):
                    stopped.result(.05)
                self.assertEqual("stopping", audio.info()["state"])
                with self.assertRaisesRegex(OSError, "closing"):
                    audio.start(lambda _: None)
            finally:
                release.set()
            self.assertEqual("idle", stopped.result(1)["state"])
        self.assertFalse(audio.info()["session_open"])
        self.assertEqual(1, transport.opens)

    def test_repeat_start_stop(self):
        t=FakeTransport()
        a=AudioSession(t)
        for _ in range(20):
            a.start(lambda _:None)
            a.stop()
        self.assertEqual(20,t.opens)
        self.assertEqual(20,t.closes)
        self.assertFalse(a.info()["session_open"])

    def test_bad_host_has_safe_diagnostic_before_network(self):
        from deep_robotics.lynx_m20.hikvision_audio import AudioConfigError, HikvisionTransport, tls_settings
        for value in (None, True, 1, "", "invalid.example", "127.0.0.1/path", "::1"):
            t = HikvisionTransport({"exclusive": True, "host": value})
            t._session = Mock()
            for validate in (t.open, lambda: tls_settings(t.config)):
                with self.subTest(host=value), self.assertRaisesRegex(AudioConfigError, "M20_AUDIO_HOST"):
                    validate()
            t._session.assert_not_called()

    def test_config_rejected_before_network(self):
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport
        for cfg in ({}, {"host": "127.0.0.1", "exclusive": True, "scheme": "http"}):
            t=HikvisionTransport(cfg)
            t._session=Mock()
            with self.assertRaises(ValueError):
                t.open()
            t._session.assert_not_called()

    def test_exact_config_restore(self):
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport, CHANNEL
        import xml.etree.ElementTree as ET
        original=b"<TwoWayAudioChannel xmlns='urn:device:audio' version='2.0'><enabled>false</enabled><audioCompressionType>G.711ulaw</audioCompressionType><audioInputType>LineIn</audioInputType><audioOutputType>LineOut</audioOutputType><speakerVolume>37</speakerVolume></TwoWayAudioChannel>"
        caps=b'<TwoWayAudioChannel><audioInputType opt="MicIn,LineIn"/><audioOutputType opt="Speaker,LineOut"/></TwoWayAudioChannel>'
        state={"raw":original,"opens":0,"closes":0}
        t = HikvisionTransport({"host": "127.0.0.1", "exclusive": True})
        t._session=Mock()
        def xml(method,path,data=None):
            if path.endswith("deviceInfo"):
                raw=b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>"
            elif path.endswith("capabilities"): raw=caps
            elif path==CHANNEL:
                if method=="PUT": state["raw"]=data
                raw=state["raw"]
                if method == "GET" and state["closes"]:
                    raw = raw.replace(b"</TwoWayAudioChannel>", b"<statusCode>1</statusCode></TwoWayAudioChannel>")
            else:
                state["opens" if path.endswith("open") else "closes"]+=1
                raw=b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>"
            return raw,ET.fromstring(raw)
        t._xml=xml
        t.open()
        self.assertEqual("{urn:device:audio}TwoWayAudioChannel", ET.fromstring(state["raw"]).tag)
        self.assertIn(b"<audioInputType>MicIn</audioInputType>", state["raw"])
        self.assertIn(b"<audioOutputType>LineOut</audioOutputType>", state["raw"])
        self.assertIn(b"<speakerVolume>37</speakerVolume>", state["raw"])
        self.assertEqual(1,state["opens"])
        t.close()
        self.assertEqual(original,state["raw"])
        self.assertEqual(1,state["closes"])
        self.assertIsNone(t.original)
        # An abandoned temporary profile is not ownership evidence after a crash.
        state["raw"] = original.replace(b"LineIn", b"MicIn").replace(b"LineOut", b"Speaker")
        with self.assertRaisesRegex(ValueError, "baseline"):
            t.open()
        self.assertEqual((1, 1), (state["opens"], state["closes"]))
        # Explicitly approved profile. No config writes, even on a failed verification retry.
        import hashlib
        import json
        approved = state["raw"]
        state["closes"] = 0
        fields = {n.tag.split("}")[-1]: n.text for n in ET.fromstring(approved)}
        digest = hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()
        t.config.update(baseline_sha256=digest, speaker_volume=37)
        t._xml = Mock(side_effect=xml)
        state["raw"] = approved.replace(b"37", b"36")
        with self.assertRaisesRegex(ValueError, "baseline"):
            t.open()
        state["raw"] = approved
        t.open()
        state["raw"] = original
        for _ in range(2):
            with self.assertRaisesRegex(OSError, "restore"):
                t.close()
        state["raw"] = approved
        t.close()
        self.assertFalse(any(c.args[:2] == ("PUT", CHANNEL) for c in t._xml.call_args_list))
        self.assertIsNone(t.original)


class TransportTests(unittest.TestCase):
    def test_control_timeouts_leave_room_for_cleanup_during_join(self):
        from pathlib import Path
        import yaml
        from deep_robotics.lynx_m20.hikvision_audio import CHANNEL, HikvisionTransport, WORKER_JOIN_TIMEOUT
        transport = HikvisionTransport({})
        transport.control = Mock()
        transport.base = "https://127.0.0.1"
        transport.control.request.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            transport._xml("PUT", CHANNEL + "/close", b"")
        control = transport.control.request.call_args.kwargs["timeout"]
        with self.assertRaises(TimeoutError):
            transport._request(transport.control, "GET", CHANNEL + "/audioData", stream=True)
        stream = transport.control.request.call_args.kwargs["timeout"]
        # Include connection setup, a Digest retry and all three cleanup requests.
        self.assertLess(2 * (sum(stream) + 3 * control.total), WORKER_JOIN_TIMEOUT)
        # Stop signals cancellation before taking the card lock. At most the
        # current control exchange remains before rollback or worker shutdown.
        service = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20/deploy/service.yml"
        grace = yaml.safe_load(service.read_text())["deep-robotics-lynx-m20"]["stop_grace_period"]
        # A stop already joining a worker may still need a second cleanup.
        # Allow two 3 s bridge changes, 5 s for child/receiver shutdown
        # and 5 s for other cards, MCP shutdown and interpreter exit.
        cleanup = 2 * 3 * control.total
        rollback = 2 * control.total + 2 * cleanup
        stopping = WORKER_JOIN_TIMEOUT + cleanup
        self.assertGreater(int(grace.removesuffix("s")), max(rollback, stopping) + 2 * 3 + 5 + 5)

    def test_secret_and_xml_errors_reject_without_disclosing_content(self):
        import io
        from unittest.mock import patch
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport
        with self.assertRaisesRegex(ValueError, "credential"):
            HikvisionTransport({"credential_file": 1})._session()
        for raw in (b'[]', b'null', b'{"username":"test"}'):
            with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(raw)):
                with self.assertRaisesRegex(ValueError, "invalid credential file"):
                    HikvisionTransport({})._session()
        transport = HikvisionTransport({})
        response = Mock(status_code=200)
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        response.raw.read.return_value = b'<!DOCTYPE x [<!ENTITY x "private">]><x>&x;</x>'
        transport._request = Mock(return_value=response)
        with self.assertRaisesRegex(ValueError, "unsupported ISAPI XML"):
            transport._xml("GET", "/ISAPI/test")
        for code in ("", "0", "4"):
            response.raw.read.return_value = f"<ResponseStatus><statusCode>{code}</statusCode></ResponseStatus>".encode()
            with self.subTest(status=code), self.assertRaises(OSError):
                transport._xml("PUT", "/ISAPI/test", b"")
        from deep_robotics.lynx_m20.hikvision_audio import CHANNEL
        session = b"<TwoWayAudioSession><sessionId>1</sessionId></TwoWayAudioSession>"
        for path, raw in ((CHANNEL, session), (CHANNEL + "/close", session),
                          (CHANNEL + "/open", session.replace(b">1<", b"> <")),
                          (CHANNEL + "/open", session.replace(b"sessionId", b"other")),
                          (CHANNEL + "/open", session.replace(b"<sessionId>", b"<statusCode>4</statusCode><sessionId>"))):
            response.raw.read.return_value = raw
            with self.subTest(path=path, raw=raw), self.assertRaises(OSError):
                transport._xml("PUT", path, b"")

    def test_https_session_uses_mounted_ca_and_device_cn(self):
        import io, requests
        from unittest.mock import patch
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport, DeviceTLSAdapter
        cfg={"host":"127.0.0.1","scheme":"https","credential_file":"/run/secrets/hikvision/m20_hikvision.json",
             "tls_ca_file":"/run/secrets/hikvision/m20_hikvision_device_cert.pem",
             "tls_server_name":"audio.test"}
        with patch("deep_robotics.lynx_m20.hikvision_client.Path.open",return_value=io.BytesIO(b'{"username":"u","password":"p"}')):
            session=HikvisionTransport(cfg)._session()
        self.assertEqual(cfg["tls_ca_file"],session.verify)
        adapter=session.get_adapter("https://127.0.0.1/ISAPI/System/deviceInfo")
        self.assertIsInstance(adapter,DeviceTLSAdapter)
        request=requests.Request("GET","https://127.0.0.1/ISAPI/System/deviceInfo").prepare()
        _,options=adapter.build_connection_pool_key_attributes(request,session.verify)
        self.assertEqual(cfg["tls_server_name"],options["server_hostname"])
        self.assertEqual(cfg["tls_server_name"],options["assert_hostname"])
        import ssl
        from urllib3.util.ssl_ import ssl_wrap_socket
        context = options["ssl_context"]
        self.assertTrue(context.hostname_checks_common_name)
        self.assertEqual(ssl.CERT_REQUIRED, context.verify_mode)
        self.assertEqual(cfg["tls_ca_file"], options["ca_certs"])
        self.assertEqual(0, context.cert_store_stats()["x509_ca"])
        # Exercise urllib3's actual CA loading with a public test bundle.
        # Only the final socket wrap is mocked, so this never connects.
        with patch.object(ssl.SSLContext, "wrap_socket"):
            ssl_wrap_socket(Mock(), ssl_context=context, ca_certs=requests.certs.where(),
                            server_hostname=options["server_hostname"])
        self.assertGreater(context.cert_store_stats()["x509_ca"], 0)
        session.close()

    def test_rx_fragmentation_is_not_published_as_partial_frame(self):
        import threading
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport
        t=HikvisionTransport({})
        s=Mock()
        s.__enter__=Mock(return_value=s)
        s.__exit__=Mock(return_value=False)
        t._session=Mock(return_value=s)
        r=Mock()
        r.__enter__=Mock(return_value=r)
        r.__exit__=Mock(return_value=False)
        r.status_code=200
        r.headers={"Content-Type":"audio/basic"}
        r.iter_content.return_value=iter([bytes([255])*31,bytes([255])*129,bytes([255])*80])
        t._request=Mock(return_value=r)
        received=[]
        with self.assertRaises(OSError):
            t.receive(threading.Event(),received.append)
        self.assertEqual([bytes([255])*160],received)


class LaunchTests(unittest.TestCase):
    def test_worker_launch_failure_releases_channel(self):
        from unittest.mock import Mock, patch

        transport = Mock()
        transport.cleanup_failures = []
        audio = AudioSession(transport)
        with patch("threading.Thread.start", side_effect=RuntimeError("no worker")):
            with self.assertRaisesRegex(RuntimeError, "no worker"):
                audio.start(lambda data: None)
        transport.close.assert_called_once()
        assert not audio.info()["session_open"]
