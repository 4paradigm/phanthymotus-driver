"""Matrix stream lifecycle and clearing behavior against a loopback ISAPI fixture."""
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import sys
import threading
import time
from unittest.mock import Mock,patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"))
from thermometry import Thermometry
from hikvision_client import Client
from optional_query import QueryCard
from test_lynx_m20_matrix import fixture


def test_info_preserves_shared_unconfirmed_stop_state():
    card=Thermometry(None,"test",{"enabled":True})
    from unittest.mock import Mock
    card._worker = Mock()
    card._halt = Mock()
    expected={"state":"error","stream_state":"stop_unconfirmed","available":False}
    with patch.object(QueryCard,"info",return_value=expected):
        assert card.info()==expected


def test_loopback_stream_start_repeat_timeout_clear_recovery_stop():
    mode=["good"]
    paths=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def do_GET(self):
            paths.append(self.path)
            data=fixture()
            if mode[0]=="slow":
                time.sleep(.25)
            self.send_response(200)
            self.send_header("Content-Type","multipart/mixed; boundary=b")
            self.send_header("Content-Length",str(len(data)+100 if mode[0]=="truncated" else len(data)))
            self.end_headers()
            try:
                self.wfile.write(data[:50] if mode[0]=="truncated" else data)
            except (OSError,ConnectionError):
                pass
    server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
    server.daemon_threads=True
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    cfg={"enabled":True,"host":"127.0.0.1","scheme":"http","http_port":server.server_port,
         "allow_plain_http":True,"channel_id":2,"matrix_width":2,"matrix_height":2,
         "matrix_float32_c_verified":True,"frequency_hz":1,"request_timeout_s":.1}
    card=Thermometry(None,"test",cfg,Client(cfg))
    seen=[]
    arrived=threading.Event()
    def publish(sample):
        seen.append(sample)
        arrived.set()
    card._publish=publish
    def wait_for(predicate):
        deadline=time.monotonic()+2.5
        while time.monotonic()<deadline:
            if predicate():
                return True
            arrived.wait(.02)
            arrived.clear()
        return False
    try:
        with patch("hikvision_client.credentials_from_config",return_value=("fixture","fixture")):
            card.start()
            assert card.info()["state"]=="idle" and not paths
            assert card.dispatch("start",{})["state"]=="running"
            worker=card._worker
            assert card.dispatch("start",{})["state"]=="running" and worker is card._worker
            assert wait_for(lambda:seen and seen[-1]["data_status"]=="fresh")
            assert seen[-1]["mean_c"]==25
            assert "data" not in card.info()
            mode[0]="slow"
            assert wait_for(lambda:seen[-1]["data_status"]=="unavailable")
            assert seen[-1]["data"] is None and seen[-1]["max_c"] is None
            assert card.info()["available"] is False
            mode[0]="good"
            assert wait_for(lambda:seen[-1]["data_status"]=="fresh")
            previous=len(seen)
            mode[0]="truncated"
            assert wait_for(lambda:len(seen)>previous and seen[-1]["data_status"]=="unavailable")
            assert seen[-1]["data"] is None and seen[-1]["max_c"] is None
            assert worker.is_alive()
            previous=len(seen)
            mode[0]="good"
            assert wait_for(lambda:len(seen)>previous and seen[-1]["data_status"]=="fresh")
            assert card.stop()["state"]=="idle"
            count=len(seen)
            assert not worker.is_alive() and card.info()["available"] is False
            assert card.stop()["state"]=="idle"
            time.sleep(.06)
            assert len(seen)==count
            assert card.dispatch("start",{})["state"]=="running"
            assert wait_for(lambda:len(seen)>count)
            assert card.stop()["state"]=="idle"
    finally:
        card.stop()
        server.shutdown();server.server_close();thread.join(1)
    assert all(p=="/ISAPI/Thermal/channels/2/thermometry/jpegPicWithAppendData?format=json" for p in paths)


def test_invalid_frame_emits_null_matrix_and_frequency_is_bounded():
    client=Mock()
    client.request_response.return_value=("multipart/mixed; boundary=b",fixture(p2pDataLen=12))
    cfg={"enabled":True,"channel_id":2,"matrix_width":2,"matrix_height":2,"matrix_float32_c_verified":True}
    card=Thermometry(None,"test",cfg,client)
    sample=card._stream_matrix()
    assert sample["data"] is None and sample["data_status"]=="unavailable"
    for freq in (0,True,2,float("nan")):
        card.cfg={**cfg,"frequency_hz":freq}
        assert card.dispatch("start",{})["state"]=="error"
    assert card._worker is None
