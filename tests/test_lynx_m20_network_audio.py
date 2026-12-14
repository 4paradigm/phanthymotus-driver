import sys, time, unittest
from pathlib import Path
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"))
from hikvision_audio import AudioSession, pcm_to_ulaw, ulaw_to_pcm

class FakeTransport:
    def __init__(self):
        self.opens=self.closes=0
        self.played=[]
    def open(self): self.opens+=1
    def close(self): self.closes+=1
    def receive(self, stop, emit):
        while not stop.wait(.005): emit(bytes([255])*160)
    def transmit(self, stop, frame):
        while not stop.wait(.005):
            self.played.append(frame())

def wait(predicate):
    until=time.monotonic()+2
    while time.monotonic()<until:
        if predicate(): return True
        time.sleep(.005)
    return False

class NetworkAudioTests(unittest.TestCase):
    def test_receive_timeout_exhausts_retry_budget_and_releases_session(self):
        import requests
        transport = FakeTransport()
        transport.receive = Mock(side_effect=requests.Timeout("test-only timeout"))
        audio = AudioSession(transport)
        try:
            audio.start("rx", lambda data: None)
            self.assertTrue(wait(lambda: audio.info("rx")["state"] == "error"))
            self.assertEqual(3, transport.receive.call_count)
            self.assertEqual(2, audio.info("rx")["reconnect_attempts"])
            self.assertEqual("Timeout", audio.info("rx")["last_error"])
            self.assertFalse(audio.info("rx")["session_open"])
            self.assertEqual(1, transport.closes)
        finally:
            audio.stop("rx")

    def test_tls_failure_is_not_retried_or_allowed_to_close_the_other_direction(self):
        import requests
        transport = FakeTransport()
        transport.receive = Mock(side_effect=requests.exceptions.SSLError("test-only trust failure"))
        audio = AudioSession(transport)
        try:
            audio.start("tx")
            audio.start("rx", lambda data: None)
            self.assertTrue(wait(lambda: audio.info("rx")["state"] == "error"))
            self.assertEqual(1, transport.receive.call_count)
            self.assertEqual(0, audio.info("rx")["reconnect_attempts"])
            self.assertEqual("SSLError", audio.info("rx")["last_error"])
            self.assertEqual(0, transport.closes)
            self.assertTrue(audio.info("tx")["session_open"])
        finally:
            audio.stop("rx")
            audio.stop("tx")

    def test_receive_reconnects_without_closing_the_other_direction(self):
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
            audio.start("tx")
            audio.start("rx", lambda data: None)
            self.assertTrue(wait(lambda: audio.info("rx")["frames"] == 1))
            self.assertEqual(1, audio.info("rx")["reconnect_attempts"])
            self.assertEqual(1, transport.opens)
            self.assertEqual(0, transport.closes)
            audio.stop("rx")
            self.assertEqual("running", audio.info("tx")["state"])
        finally:
            audio.stop("rx")
            audio.stop("tx")
        self.assertEqual(1, transport.closes)

    def test_transmit_reconnect_discards_audio_queued_before_disconnect(self):
        import requests, threading
        transport = FakeTransport()
        fail = threading.Event()
        resumed = threading.Event()
        played = []
        calls = 0

        def transmit(stop, frame):
            nonlocal calls
            calls += 1
            if calls == 1:
                fail.wait(2)
                raise requests.ConnectionError("transient test failure")
            resumed.set()
            while not stop.wait(.005):
                played.append(frame())

        transport.transmit = transmit
        audio = AudioSession(transport)
        audio.start("tx")
        old_pcm = bytes.fromhex("e803") * 1600
        new_pcm = bytes.fromhex("d007") * 320
        try:
            self.assertTrue(audio.offer(old_pcm))
            fail.set()
            self.assertTrue(resumed.wait(2))
            self.assertTrue(wait(lambda: audio.info("tx")["state"] == "running"))
            self.assertEqual(0, audio.info("tx")["buffer_frames"])
            self.assertEqual(5, audio.info("tx")["frames_dropped"])
            self.assertTrue(audio.offer(new_pcm))
            self.assertTrue(wait(lambda: pcm_to_ulaw(new_pcm) in played))
            self.assertNotIn(pcm_to_ulaw(old_pcm[:640]), played)
        finally:
            fail.set()
            audio.stop("tx")

    def test_tts_prebuffer_is_ordered_and_bounded_by_audio_duration(self):
        import threading
        from hikvision_audio import MAX_QUEUE_FRAMES
        transport = FakeTransport()
        consume = threading.Event()
        transmitted = []

        def transmit(stop, frame):
            consume.wait(1)
            while not stop.wait(.001):
                transmitted.append(frame())

        transport.transmit = transmit
        audio = AudioSession(transport)
        audio.start("tx")
        try:
            # The real Core TTS publishes five 100 ms chunks before pacing.
            chunks = [int(value).to_bytes(2, "little", signed=True) * 1600
                      for value in (1000, 2000, 3000, 4000, 5000)]
            for chunk in chunks:
                self.assertTrue(audio.offer(chunk))
            self.assertEqual(25, audio.info("tx")["buffer_frames"])
            for _ in range((MAX_QUEUE_FRAMES - 25) // 5):
                self.assertTrue(audio.offer(chunks[-1]))
            self.assertFalse(audio.offer(chunks[-1]))
            self.assertEqual(MAX_QUEUE_FRAMES, audio.info("tx")["buffer_frames"])
            consume.set()
            self.assertTrue(wait(lambda: audio.info("tx")["frames"] >= MAX_QUEUE_FRAMES))
            expected = [pcm_to_ulaw(chunk[:640]) for chunk in chunks for _ in range(5)]
            self.assertEqual(expected, transmitted[:25])
            self.assertEqual(5, audio.info("tx")["frames_dropped"])
        finally:
            consume.set()
            audio.stop("tx")
        self.assertEqual(0, audio.info("tx")["buffer_frames"])
        self.assertFalse(audio.offer(chunks[0]))

    def test_stop_cancels_an_inflight_device_open_without_starting_audio(self):
        import threading
        from unittest.mock import patch
        from types import SimpleNamespace
        from test_lynx_m20_microphone import modules
        from microphone import HikvisionMicrophonePlugin

        opening, release = threading.Event(), threading.Event()
        transport = FakeTransport()

        def open_device():
            transport.opens += 1
            opening.set()
            release.wait(2)

        transport.open = open_device
        transport.receive = Mock()
        audio = AudioSession(transport)
        card = HikvisionMicrophonePlugin(SimpleNamespace(core=Mock()), "test", {"enabled": True}, audio)
        started, stopped = [], []
        with patch.dict(sys.modules, modules()):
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
        self.assertEqual(bytes([255])*160,pcm_to_ulaw(bytes(640)))
        self.assertEqual(bytes(640),ulaw_to_pcm(bytes([255])*160))
        self.assertEqual(640,len(ulaw_to_pcm(pcm_to_ulaw(bytes.fromhex("e803")*320))))
        with self.assertRaises(ValueError): pcm_to_ulaw(b"x")

    def test_independent_leases_both_orders(self):
        for order in (("rx","tx"),("tx","rx")):
            with self.subTest(order=order):
                t=FakeTransport(); a=AudioSession(t); received=[]
                for direction in order:
                    a.start(direction,received.append if direction=="rx" else None)
                self.assertTrue(wait(lambda:received and t.played))
                self.assertEqual(1,t.opens)
                self.assertTrue(a.offer(bytes.fromhex("e803")*320))
                self.assertTrue(wait(lambda:any(x!=bytes([255])*160 for x in t.played)))
                a.stop(order[0])
                self.assertEqual(0,t.closes)
                self.assertEqual("running",a.info(order[1])["state"])
                a.stop(order[1])
                self.assertEqual(1,t.closes)
                self.assertEqual("idle",a.info(order[1])["state"])

    def test_fault_releases_last_lease(self):
        t=FakeTransport()
        def fail(*args): raise OSError("test fault")
        t.receive=fail
        a=AudioSession(t)
        a.start("rx",lambda _:None)
        self.assertTrue(wait(lambda:a.info("rx")["state"]=="error" and t.closes==1))
        self.assertNotIn("test fault",a.info("rx")["last_error"])

    def test_open_failure_does_not_spawn(self):
        t=FakeTransport(); t.open=Mock(side_effect=OSError("private"))
        a=AudioSession(t)
        with self.assertRaises(OSError): a.start("tx")
        self.assertFalse(a.offer(bytes(640)))
        self.assertEqual(0,t.closes)


class FailureTests(unittest.TestCase):
    def test_device_close_failure_still_restores_original_configuration(self):
        import xml.etree.ElementTree as ET
        from hikvision_audio import HikvisionTransport, CHANNEL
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
        transport._xml.side_effect=lambda *args: (raw,ET.fromstring(raw))
        transport.close()
        self.assertIsNone(transport.control)

    def test_device_cleanup_retains_both_failures_without_private_details(self):
        from hikvision_audio import HikvisionTransport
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
        a.start("rx",lambda _:None)
        a.stop("rx")
        self.assertEqual("error",a.info("rx")["state"])
        self.assertEqual("OSError",a.info("rx")["session_error"])
        with self.assertRaises(RuntimeError): a.start("tx")
        t.close.side_effect=None
        a.stop("rx")
        self.assertIsNone(a.info("rx")["session_error"])
        self.assertFalse(a.info("rx")["session_open"])

    def test_repeat_start_stop(self):
        t=FakeTransport()
        a=AudioSession(t)
        for _ in range(20):
            a.start("rx",lambda _:None)
            a.start("tx")
            a.stop("rx")
            a.stop("tx")
        self.assertEqual(20,t.opens)
        self.assertEqual(20,t.closes)
        self.assertFalse(a.info("rx")["session_open"])

    def test_tx_fault_does_not_close_rx(self):
        t=FakeTransport()
        a=AudioSession(t)
        t.transmit=Mock(side_effect=OSError("unexpected end"))
        try:
            a.start("rx",lambda _:None)
            a.start("tx")
            self.assertTrue(wait(lambda:a.info("tx")["state"]=="error"))
            self.assertTrue(wait(lambda:a.info("rx")["state"]=="running"))
            self.assertEqual(0,t.closes)
        finally:
            a.stop("rx")
        self.assertEqual(1,t.closes)

    def test_config_rejected_before_network(self):
        from hikvision_audio import HikvisionTransport
        for cfg in ({},{"exclusive":True,"scheme":"http"},{"exclusive":True,"speaker_volume":100}):
            t=HikvisionTransport(cfg)
            t._session=Mock()
            with self.assertRaises(ValueError):
                t.open()
            t._session.assert_not_called()

    def test_exact_config_restore(self):
        from hikvision_audio import HikvisionTransport, CHANNEL
        import xml.etree.ElementTree as ET
        original=b"<TwoWayAudioChannel><enabled>false</enabled><audioCompressionType>G.711ulaw</audioCompressionType><audioInputType>LineIn</audioInputType><audioOutputType>LineOut</audioOutputType><speakerVolume>50</speakerVolume></TwoWayAudioChannel>"
        caps=b'<TwoWayAudioChannel><audioInputType opt="MicIn,LineIn"/><audioOutputType opt="Speaker,LineOut"/></TwoWayAudioChannel>'
        state={"raw":original,"opens":0,"closes":0}
        t=HikvisionTransport({"exclusive":True,"scheme":"http","allow_http":True})
        t._session=Mock()
        def xml(method,path,data=None):
            if path.endswith("deviceInfo"):
                raw=b"<DeviceInfo><model>HM-TD5767T-7/W</model></DeviceInfo>"
            elif path.endswith("capabilities"): raw=caps
            elif path==CHANNEL:
                if method=="PUT": state["raw"]=data
                raw=state["raw"]
            else:
                state["opens" if path.endswith("open") else "closes"]+=1
                raw=b"<ResponseStatus><statusCode>1</statusCode></ResponseStatus>"
            return raw,ET.fromstring(raw)
        t._xml=xml
        t.open()
        self.assertIn(b"MicIn",state["raw"])
        self.assertIn(b"Speaker",state["raw"])
        self.assertEqual(1,state["opens"])
        t.close()
        self.assertEqual(original,state["raw"])
        self.assertEqual(1,state["closes"])
        self.assertIsNone(t.original)

class TransportTests(unittest.TestCase):
    def test_secret_and_xml_errors_reject_without_disclosing_content(self):
        import io
        from unittest.mock import patch
        from hikvision_audio import HikvisionTransport
        for raw in (b'[]', b'null', b'{"username":"test"}'):
            with patch("hikvision_audio.Path.open", return_value=io.BytesIO(raw)):
                with self.assertRaisesRegex(ValueError, "invalid device credentials"):
                    HikvisionTransport({})._session()
        transport = HikvisionTransport({})
        response = Mock(status_code=200)
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        response.raw.read.return_value = b'<!DOCTYPE x [<!ENTITY x "private">]><x>&x;</x>'
        transport._request = Mock(return_value=response)
        with self.assertRaisesRegex(ValueError, "unsupported ISAPI XML"):
            transport._xml("GET", "/ISAPI/test")

    def test_chunked_put_delivers_audio_bytes_to_http_server(self):
        import http.server, threading, requests
        from hikvision_audio import HikvisionTransport
        received=[]
        class Handler(http.server.BaseHTTPRequestHandler):
            def do_PUT(self):
                self.connection.settimeout(2)
                received.append((self.headers.get("Transfer-Encoding"),self.headers.get("Content-Length")))
                body=bytearray()
                while True:
                    size=int(self.rfile.readline().strip(),16)
                    if size==0:
                        self.rfile.readline()
                        break
                    body.extend(self.rfile.read(size))
                    self.rfile.read(2)
                received.append(bytes(body))
                self.send_response(200)
                self.end_headers()
            def log_message(self,*args):
                pass
        server=http.server.ThreadingHTTPServer(("127.0.0.1",0),Handler)
        worker=threading.Thread(target=server.serve_forever,daemon=True)
        worker.start()
        try:
            t=HikvisionTransport({})
            t.base=f"http://127.0.0.1:{server.server_port}"
            t._session=lambda:requests.Session()
            primed=Mock()
            primed.__enter__=Mock(return_value=primed)
            primed.__exit__=Mock(return_value=False)
            primed.status_code=200
            t._request=Mock(return_value=primed)
            stop=threading.Event()
            sent=0
            def frame():
                nonlocal sent
                sent+=1
                if sent>=3:stop.set()
                return bytes([sent])*160
            self.assertEqual("http_200",t.transmit(stop,frame))
            self.assertEqual(("chunked",None),received[0])
            self.assertEqual(bytes([1])*160+bytes([2])*160+bytes([3])*160,received[1])
        finally:
            server.shutdown()
            server.server_close()
            worker.join(2)
    def test_https_session_uses_mounted_ca_and_device_cn(self):
        import io, requests
        from unittest.mock import patch
        from hikvision_audio import HikvisionTransport, DeviceTLSAdapter
        cfg={"host":"10.21.31.64","scheme":"https","credential_file":"/run/secrets/m20_hikvision.json",
             "tls_ca_file":"/run/secrets/m20_hikvision_device_cert.pem",
             "tls_server_name":"f74c63dd8978f53f1d0e7766cc6c7a5d"}
        with patch("hikvision_audio.Path.open",return_value=io.BytesIO(b'{"username":"u","password":"p"}')):
            session=HikvisionTransport(cfg)._session()
        self.assertEqual(cfg["tls_ca_file"],session.verify)
        adapter=session.get_adapter("https://10.21.31.64/ISAPI/System/deviceInfo")
        self.assertIsInstance(adapter,DeviceTLSAdapter)
        request=requests.Request("GET","https://10.21.31.64/ISAPI/System/deviceInfo").prepare()
        _,options=adapter.build_connection_pool_key_attributes(request,session.verify)
        self.assertEqual(cfg["tls_server_name"],options["server_hostname"])
        self.assertEqual(cfg["tls_server_name"],options["assert_hostname"])
        import ssl
        self.assertTrue(options["ssl_context"].hostname_checks_common_name)
        self.assertEqual(ssl.CERT_REQUIRED,options["ssl_context"].verify_mode)
        session.close()
    def test_streamed_put_contract_and_requested_stop(self):
        import threading, requests
        from hikvision_audio import HikvisionTransport
        t=HikvisionTransport({})
        t.base="http://127.0.0.1"
        session=requests.Session()
        t._session=Mock(return_value=session)
        prime=Mock()
        prime.__enter__=Mock(return_value=prime)
        prime.__exit__=Mock(return_value=False)
        prime.status_code=200
        t._request=Mock(return_value=prime)
        stop=threading.Event()
        def send(prepared,**kwargs):
            self.assertEqual("PUT",prepared.method)
            self.assertNotIn("Content-Length",prepared.headers)
            self.assertEqual("chunked",prepared.headers["Transfer-Encoding"])
            it=iter(prepared.body)
            self.assertEqual(bytes([255])*160,next(it))
            stop.set()
            self.assertEqual([],list(it))
            raise requests.ConnectionError()
        session.send=Mock(side_effect=send)
        self.assertEqual("no_final_response_on_requested_stop",t.transmit(stop,lambda:bytes([255])*160))
        stop.clear()
        session.send.side_effect=requests.ConnectionError()
        with self.assertRaises(requests.ConnectionError):
            t.transmit(stop,lambda:bytes([255])*160)

    def test_rx_fragmentation_is_not_published_as_partial_frame(self):
        import threading
        from hikvision_audio import HikvisionTransport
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

if __name__=="__main__": unittest.main()
