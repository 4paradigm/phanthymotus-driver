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
            self.assertEqual("0",prepared.headers["Content-Length"])
            self.assertNotIn("Transfer-Encoding",prepared.headers)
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
