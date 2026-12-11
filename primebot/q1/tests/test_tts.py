"""TTS contract, real-terminal correlation, RPC failures and shared-link isolation."""
import sys
import time
import multiprocessing as mp
from pathlib import Path
from types import SimpleNamespace as N
from concurrent.futures import Future
from contextlib import ExitStack
from unittest.mock import Mock, patch
import pytest
sys.path[:0] = [str(Path(__file__).resolve().parents[i]) for i in (1, 3)]
from tts import DOMAIN, NativeTtsCard, SERVICES, SpeechAction, TtsSession
from loco import LocoCard


@pytest.fixture
def env():
    node, replies = Mock(), []
    clients = {a: Mock() for a in SERVICES}
    kinds = {a: N(Request=lambda: N(header=N(header=N()), request=N(header=N()), tts_req=N(priority_level=N())))
             for a in SERVICES}
    node.create_client.side_effect = list(clients.values())
    for action, c in clients.items():
        c.srv_type = kinds[action]
        c.service_is_ready.return_value, c.call_async.side_effect = True, lambda _: Future()
    modules = {"aimdk_msgs": N(srv=N(**{SERVICES[a]: k for a, k in kinds.items()})),
               "aimdk_msgs.msg": N(TtsStatus=object), "rclpy.qos": N(qos_profile_sensor_data=None)}
    with patch.dict(sys.modules, modules):
        session = TtsSession(node, replies.append)
    yield session, clients, replies
    session.close()


def begin(env, action="speak", args=None, rid="a"):
    s, clients, replies = env
    s.handle(rid, (action, args or {"text": "test"}), time.monotonic() + 13)
    s.tick()
    return s.pending.get(rid)


@pytest.mark.parametrize("action,args", [("speak", {"text": x}) for x in ("", " ", None, [], "x"*4097)]
                         + [("speak", {"text": "x", "interrupt": x}) for x in ("true", 1)]
                         + [("set_volume", {"volume": x}) for x in (-1, 101, True, 1.5, "30")]
                         + [("interrupt", {"trace_id": x}) for x in (None, "", " ", 1, "x"*129)])
def test_validation(action, args):
    with pytest.raises(ValueError):
        NativeTtsCard(Mock()).dispatch(action, args)


@pytest.mark.parametrize("code,expected", [(3, "completed"), (4, "stopped"), (5, "failed"), (7, "failed"), (6, None)])
def test_terminal(env, code, expected):
    s, clients, replies = env
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        begin(env, args={"text": "x", "_trace": "owned", "_completion": writer})
        for domain, trace in (("other", "owned"), (DOMAIN, "other")):
            s.observe(N(domain=domain, trace_id=trace, tts_status=N(value=3), error_message=""))
            assert not reader.poll()
        if code == 4:
            stop = begin(env, "interrupt", {"trace_id": "owned"}, rid="stop")
            assert clients["interrupt"].call_async.call_args.args[0].trace_id == "owned"
            stop["future"].set_result(N(header=N(header=N(code=0), status=N(value=1), message="")))
            s.tick()
            assert not reader.poll()
        s.observe(N(domain=DOMAIN, trace_id="owned", tts_status=N(value=code), error_message=""))
        assert (reader.recv()["state"] if reader.poll() else None) == expected
        if expected is None:
            s.playing["owned"] = (writer, 0)
            s.tick()
            assert reader.recv()["state"] == "failed"


def test_rpc_and_interrupt(env):
    s, clients, replies = env
    first = begin(env)
    begin(env, args={"text": "new", "interrupt": True}, rid="b")
    assert not first["future"].done() and clients["speak"].call_async.call_args.args[0].tts_req.is_interrupted
    first["until"] = 0
    s.tick()
    assert replies[-1][2]["execution_uncertain"] and clients["speak"].call_async.call_count == 2
    clients["speak"].remove_pending_request.assert_called_once()


@pytest.mark.parametrize("ready", [False, True])
def test_sentence_stop_preserves_other_playback(env, ready):
    s, clients, replies = env
    clients["speak"].service_is_ready.return_value = ready
    with ExitStack() as cleanup:
        readers = {}
        for trace in ("one", "two"):
            reader, writer = mp.Pipe(duplex=False)
            cleanup.callback(reader.close)
            cleanup.callback(writer.close)
            readers[trace] = reader
            begin(env, args={"text": trace, "_trace": trace, "_completion": writer}, rid=trace)
        begin(env, "interrupt", {"trace_id": "missing"}, rid="missing")
        assert replies[-1][2]["error"] == "unknown_trace" and set(s.playing) == {"one", "two"}
        begin(env, "interrupt", {"trace_id": "one"}, rid="stop-one")
        if ready:
            assert clients["interrupt"].call_async.call_args.args[0].trace_id == "one"
            s.observe(N(domain=DOMAIN, trace_id="one", tts_status=N(value=4), error_message=""))
        assert readers["one"].poll() and not readers["two"].poll() and "two" in s.playing
        begin(env, "interrupt_all", rid="stop-all")
        if ready:
            assert clients["interrupt"].call_async.call_args.args[0].trace_id == "two"
        assert clients["speak"].call_async.call_count == (2 if ready else 0)
        s.close()


def test_contract_lifecycle_and_acp():
    link = Mock(mp=mp.get_context("spawn"))
    link.request.return_value = {"ret": 0}
    card = NativeTtsCard(link)
    s = card.get_tool()["inputSchema"]
    assert s["x-resource"] == "mouth" and s["x-completion"]["actions"] == ["speak"]
    assert s["x-hooks"]["on_interrupt_speak"] == {"action": "interrupt_all"}
    assert set(s["x-action-params"]) == {*SERVICES, "interrupt_all"} and "voice" not in s["properties"]
    assert s["x-action-params"]["interrupt"]["params"] == ["trace_id"]
    assert card.dispatch("start", {})["state"] == "ready"
    assert card.dispatch("stop", {})["state"] == "idle" and card.dispatch("speak", {"text": "x"})["error"] == "stopped"
    card.link.request.assert_not_called()
    card.start()
    with patch("acp.Thread") as thread:
        action = card.dispatch("speak", {"text": "x"})["action_id"]
        assert isinstance(action, SpeechAction)
        LocoCard(link).response_sent(action)
        thread.assert_not_called()
        card.response_sent(action)
        thread.assert_called_once()
        action.completion[0].close()
