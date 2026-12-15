"""Safety and telemetry contract of the Bumi read-only action. No real DDS or robot."""
import importlib
import json
import math
from pathlib import Path
import subprocess
import threading

import pytest


BUMI = Path(__file__).resolve().parents[1] / "noetix/bumi"


@pytest.fixture
def modules(monkeypatch):
    monkeypatch.syspath_prepend(str(BUMI))
    check = importlib.import_module("waist_check")
    card = importlib.import_module("waist_control")
    monkeypatch.setattr(check, "_READER", BUMI/"does-not-exist")
    return check, card


def frame(i):
    # ID 20 first, not last. Arrival time has a known unit, motor time does not.
    return dict(stamp=100+i, t_ns=1_000_000_000+i*300_000_000, mode=2,
                ids=list(reversed(range(21))), q=[-math.pi/6]+[0]*20, dq=[0]*21,
                errors=[0]*21, ori=[0,0,0,1], gyro=[0]*3, acc=[0,0,9.8])


def encode(frames):
    return b"\n".join(json.dumps(f).encode() for f in frames)


def fake_reader(monkeypatch, check, data=b"", code=0):
    class Child:
        def __init__(self, argv, **kwargs):
            assert argv == [str(check._READER)]
            assert kwargs["stdin"] == subprocess.DEVNULL
            assert not kwargs.get("shell")
            self.returncode = code

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def communicate(self, timeout):
            return data, None

        def poll(self):
            return self.returncode

    monkeypatch.setattr(check.subprocess, "Popen", Child)


def no_session():
    pytest.fail("The diagnostic touched a motion session")


def test_read_only_isolated_from_angle_backend_and_previous_motion(modules, monkeypatch):
    check, card = modules
    fake_reader(monkeypatch, check, encode([frame(i) for i in range(3)]))
    c = card.WaistControlPlugin({}, "test", None)
    expected = c.dispatch("run", dict(angle_deg=-50))
    monkeypatch.setattr(c, "_session_factory", no_session)
    result = c.dispatch("check", {"backend":"sdk", "confirm":True, "angle_deg":999,
                                  "path":"/etc/passwd", "action_id":"untrusted"})
    assert result["state"] == "sampled" and result["last_waist_deg_right_positive"] == 30
    assert result["median_arrival_gap_ms"] == 300 and result["source_stamp_unit"] == "unknown"
    assert result["unique_frames"] == 3 and result["workmodes"] == [2]
    assert not result["position_verified"] and not result["standing_waist_supported"]
    assert result["hardware_command"] is False and "action_id" not in result
    assert not any(k in result for k in ("q", "ids", "dq", "ori", "gyro", "acc"))
    info = c.dispatch("info", {})
    assert info["last_result"] == expected and info["last_check"] == result
    assert "上次检查" in info["description"] and "30.00°" in info["description"]
    assert "local_trace" not in result and "/tmp/" not in json.dumps(info)
    if result["trace_saved"]:
        private = Path(c._trace.name)/"status.jsonl"
        assert private.name == "status.jsonl" and private.parent.stat().st_mode & 0o077 == 0
        assert private.read_bytes() == encode([frame(i) for i in range(3)])
    fake_reader(monkeypatch, check, b"", 2)
    assert c.dispatch("check", {})["reason"] == "NO_SOURCE"
    assert "30.00°" not in c.dispatch("info", {})["description"]
    if result["trace_saved"]:
        assert not private.exists()
    c.stop()


@pytest.mark.parametrize("problem", ["stale","nonzero","mode_change","zero_imu","single","short"])
def test_untrusted_samples_do_not_confirm_position(modules,problem):
    check, _ = modules
    rows = [frame(i) for i in range(3)]
    if problem=="stale":
        rows[1]["stamp"] = rows[0]["stamp"]
    elif problem=="nonzero":
        rows[0]["errors"][0]=1
    elif problem=="mode_change":
        rows[0]["mode"]=3
    elif problem=="zero_imu":
        rows[0]["ori"]=[0]*4
    elif problem=="single":
        rows=rows[:1]
    else:
        rows=rows[:2]
    r=check.summarize(encode(rows))
    assert r["state"]=="attention" and "last_waist_deg_right_positive" not in r
    if problem=="stale":
        assert r["duplicate_frames"]==1 and r["unique_frames"]==2
    if problem=="nonzero":
        assert r["joint_status"]=={"20":[1]} and "腰部状态码 1" in r["message"]


@pytest.mark.parametrize("change", [
    {"stamp":0}, {"t_ns":3}, {"stamp":True}, {"q":[True]*21}, {"ids":[0]*21},
    {"errors":[0]*20}, {"mode":False}, {"acc":[float("nan")]*3}, {"dq":[float("inf")]*21},
    {"gyro":[]}, {"q":[2.]*21}, {"ori":[0.]}, {"errors":[-1]*21}
])
def test_bad_telemetry_discarded(modules,monkeypatch,change):
    check,card=modules
    fake_reader(monkeypatch,check,encode([frame(0),{**frame(1),**change},frame(2)]))
    c=card.WaistControlPlugin({}, "test",None,session_factory=no_session)
    result=c.dispatch("check",{})
    assert result["state"]=="unavailable" and "local_trace" not in result
    assert result["hardware_command"] is False and not result["position_verified"]


@pytest.mark.parametrize("code,reason", [(1,"DDS_ERROR"),(2,"NO_SOURCE"),(3,"MULTIPLE_SOURCES"),
                                        (4,"SOURCE_CHANGED"),(5,"NO_DATA"),(6,"INVALID_DATA")])
def test_native_failure_ignores_even_valid_output(modules,monkeypatch,code,reason):
    check,card=modules
    fake_reader(monkeypatch, check, encode([frame(i) for i in range(3)]),code)
    c=card.WaistControlPlugin({}, "test", None,session_factory=no_session)
    r=c.dispatch("check",{})
    monkeypatch.setattr(c, "_waist_feedback", lambda: pytest.fail("cache fallback after rejected source"))
    assert not c.dispatch("info", {})["waist_feedback"]["available"]
    c.stop()
    assert c._trace is None and c._last_check is None
    assert r["state"]=="unavailable" and r["reason"]==reason and "local_trace" not in r


def test_unavailable_and_concurrent_cancel(modules,monkeypatch):
    check,card=modules
    c=card.WaistControlPlugin({}, "test",None,session_factory=no_session)
    assert c.dispatch("check",{})["reason"]=="READER_UNAVAILABLE"
    started=threading.Event()
    def blocking(cancel):
        started.set()
        assert cancel.wait(timeout=2)
        return {"state":"sampled"},None
    monkeypatch.setattr(check,"capture",blocking)
    results=[]
    t=threading.Thread(target=lambda:results.append(c.dispatch("check",{})))
    t.start()
    assert started.wait(timeout=2)
    for action in ("check","run","reset"):
        assert c.dispatch(action,{"angle_deg":24})["state"]=="busy"
    assert c.stop()["hardware_command"] is False
    t.join(3)
    assert results[0]["state"]=="cancelled"
    assert c.dispatch("info",{})["last_check"] is None


def test_reader_killed_on_deadline(modules,monkeypatch):
    check,_=modules
    fake_reader(monkeypatch,check)
    child=check.subprocess.Popen
    killed=[]
    monkeypatch.setattr(child,"poll",lambda self:None)
    monkeypatch.setattr(child,"kill",lambda self:killed.append("killed"),raising=False)
    monkeypatch.setattr(child,"wait",lambda self:killed.append("joined"),raising=False)
    timer=iter([0,7])
    monkeypatch.setattr(check,"time",type("Clock",(),{"monotonic":lambda:next(timer)}))
    assert check.capture(threading.Event())[0]["reason"]=="TIMEOUT"
    assert killed==["killed","joined"]


def test_build_and_no_link_to_command_api():
    docker=(BUMI/"Dockerfile").read_text()
    assert "COPY waist_check.py waist_status.cpp waist_status_build.py /work/" in docker
    assert "waist_status_build.py /work/noetix_sdk_bumi /work/waist_status" in docker
    native=(BUMI/"waist_status.cpp").read_text()
    for token in ("dds_create_writer", "dds_write(", "LowController", "HighController", "publish_cmd"):
        assert token not in native
