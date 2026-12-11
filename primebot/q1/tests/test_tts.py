"""TTS contract, real-terminal correlation, RPC failures and shared-link isolation."""
import json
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
from tts_bootstrap import INSTALL_REQUIRED, install_outcomes
from tts_outcome_bridge import Outcomes, RETENTION_S, follow_agent, read_records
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
               "aimdk_msgs.msg": N(TtsStatus=object), "rclpy.qos": N(qos_profile_sensor_data=None),
               "std_msgs.msg": N(String=object)}
    with patch.dict(sys.modules, modules):
        session = TtsSession(node, replies.append)
    node.count_publishers.return_value = 1
    session.observe_outcomes(N(data="{}"))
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


@pytest.mark.parametrize("code,expected", [(3, None), (4, None), (5, "failed"), (7, "failed"), (6, None)])
def test_terminal(env, code, expected):
    s, clients, replies = env
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        begin(env, args={"text": "x", "_trace": "owned", "_completion": writer})
        for domain, trace in (("other", "owned"), (DOMAIN, "other")):
            s.observe(N(domain=domain, trace_id=trace, tts_status=N(value=7), error_message=""))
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


@pytest.mark.parametrize("kind,state", [(0, "completed"), (1, "stopped")])
def test_native_outcome_after_link_outage(env, kind, state):
    session, clients, _ = env
    trace = "q1-tts-" + "a" * 32
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        item = begin(env, args={"text": "test", "_trace": trace, "_completion": writer})
        clients["speak"].call_async.assert_called_once()
        item["future"].set_result(N(header=N(header=N(code=0), status=N(value=1), message=""),
                                   tts_resp=N(is_success=True, trace_id=trace)))
        session.tick()
        session.observe(N(domain=DOMAIN, trace_id=trace, tts_status=N(value=4), error_message=""))
        session.observe(N(domain="", trace_id=trace + "_15PzB0MTAKhetz9bod1BMgV",
                          tts_status=N(value=4), error_message=""))
        assert not reader.poll()

        binding = (f"[2026-12-11 19:57:34.801765][Info][5050][audio.cpp:876] "
                   f"AudioSDK playback terminal accepted: run_id=run:abcd-1 session_id=playback:abcd-10 "
                   f"trace_id={trace}_15PzB0MTAKhetz9bod1BMgV input_kind=0 kind={kind} active_matches=true").encode()
        reason = "<none>" if kind == 0 else "0"
        diagnostic = json.dumps({"instance": "q1", "category": "diagnostic", "message":
                                 f"run=1; severity=0; kind=1; playback terminal: session_id=playback:abcd-10, "
                                 f"kind={kind}, accepted_bytes=115200, actual_sink=speaker, "
                                 f"stop_reason={reason}, error=<none>"}).encode()
        outcomes = Outcomes("q1")
        assert outcomes.update([binding], [diagnostic.replace(b'"q1"', b'"other"')], 10) == {}
        assert outcomes.update([], [diagnostic], 11) == {trace: state}
        session.node.count_publishers.return_value = 0
        retained = N(data=json.dumps(outcomes.update([], [], 51)))
        session.observe_outcomes(retained)
        assert not reader.poll()

        session.node.count_publishers.return_value = 1
        session.observe_outcomes(retained)
        assert reader.poll()
        result = reader.recv()
        assert result["state"] == state and result["execution_confirmed"] is True
        assert result["trace_id"] == trace and trace not in session.playing
        session.observe_outcomes(retained)  # repeated snapshots have no recipient
        assert outcomes.update([], [], 11 + RETENTION_S + 1) == {}


def test_missing_outcome_service_rejects_speech_before_vendor_send(env):
    session, clients, replies = env
    session.node.count_publishers.return_value = 0
    waiting = begin(env)
    assert waiting["future"] is None
    waiting["until"] = 0
    session.tick()
    assert replies[-1][2]["error"] == "completion_unavailable"
    clients["speak"].call_async.assert_not_called()


def test_bootstrap_waits_for_new_heartbeat_and_preserves_pending_outcome(env):
    s, clients, _ = env
    s.bootstrap.enabled = True
    with patch.object(s.bootstrap, "_install") as install:
        item = begin(env)
        s.bootstrap.worker.join()
        install.assert_called_once()
    s.bootstrap.verified_at = time.monotonic()
    s.tick()
    assert item["future"] is None
    with ExitStack() as cleanup:
        reader, writer = mp.Pipe(duplex=False)
        cleanup.enter_context(reader)
        cleanup.enter_context(writer)
        s.observe_outcomes(N(data="{}"))
        s.tick()
        assert item["future"] is not None
        begin(env, args={"text": "long", "_trace": "trace", "_completion": writer}, rid="playing")
        s.outcomes_seen = 0
        s.bootstrap.retry_at = 0
        with patch.object(s.bootstrap, "_install") as install:
            waiting = begin(env, rid="waiting")
            assert waiting["future"] is None
            install.assert_not_called()
        s.observe_outcomes(N(data='{"trace":"completed"}'))
        s.tick()
        assert reader.poll()
        assert reader.recv()["state"] == "completed" and waiting["future"] is not None


@pytest.mark.parametrize("status, uploads", [(0, False), (INSTALL_REQUIRED, True), (255, False)])
def test_ssh_only_uploads_if_service_needs_setup(tmp_path, status, uploads):
    import subprocess
    from tts_bootstrap import FILES
    for name in FILES:
        (tmp_path / name).write_text(name)
    with patch("tts_bootstrap.subprocess.run") as run, patch("tts_bootstrap.subprocess.check_output") as tar:
        run.return_value = subprocess.CompletedProcess(["ssh"], status)
        if status == 255:
            with pytest.raises(subprocess.CalledProcessError):
                install_outcomes("10.1.1.100", "run", tmp_path, tmp_path)
        else:
            install_outcomes("10.1.1.100", "run", tmp_path, tmp_path)
        assert tar.called is uploads
        command = run.call_args_list[0].args[0]
        assert "BatchMode=yes" in command and "StrictHostKeyChecking=yes" in command


def test_outcome_reader_waits_for_complete_record_and_follows_rotation(tmp_path):
    path = tmp_path / "agent.log"
    path.write_bytes(b"first\npar")
    stream = path.open("rb")
    try:
        assert read_records(stream) == [b"first"]
        assert read_records(stream) == ()
        path.rename(tmp_path / "agent.log_1")
        with (tmp_path / "agent.log_1").open("ab") as old:
            old.write(b"tial\n")
        path.write_bytes(b"next\n")
        stream, records = follow_agent(stream, path)
        assert records == [b"partial"]
        stream, records = follow_agent(stream, path)
        assert records == [b"next"]
    finally:
        stream.close()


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
            s.observe_outcomes(N(data='{"one": "stopped"}'))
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
