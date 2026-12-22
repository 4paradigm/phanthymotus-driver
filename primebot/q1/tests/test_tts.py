"""TTS contract, real-terminal correlation, RPC failures and shared-link isolation."""
import json
import os
import ssl
import sys
import threading
import time
import multiprocessing as mp
from pathlib import Path
from types import SimpleNamespace as N
from concurrent.futures import Future
from contextlib import ExitStack
from unittest.mock import Mock, call, patch
import pytest
sys.path[:0] = [str(Path(__file__).resolve().parents[i]) for i in (1, 3)]
from tts import (DOMAIN, HOOK_TIMEOUT_S, MAX_PLAYING, MAX_TEXT_LENGTH, PLAYBACK_TIMEOUT_S,
                 NativeTtsCard, SERVICES, SpeechAction, TtsSession, _HookSender)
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
    with patch.dict(sys.modules, modules), patch("tts._HookSender"):
        session = TtsSession(node, replies.append)
    yield session, clients, replies
    session.close()


def begin(env, action="speak", args=None, rid="a"):
    s, clients, replies = env
    s.handle(rid, (action, args or {"text": "test"}), time.monotonic() + 13)
    s.tick()
    return s.pending.get(rid)


@pytest.mark.parametrize("action,args", [("speak", {"text": x}) for x in ("", " ", None, [], "x" * (MAX_TEXT_LENGTH + 1))]
                         + [("speak", {"text": "x", "interrupt": x}) for x in ("true", 1)]
                         + [("set_volume", {"volume": x}) for x in (-1, 101, True, 1.5, "30")]
                         + [("interrupt", {"trace_id": x}) for x in (None, "", " ", 1, "x"*129)])
def test_validation(action, args):
    with pytest.raises(ValueError):
        NativeTtsCard(Mock()).dispatch(action, args)


def observe(session, trace, status, domain=DOMAIN):
    session.observe(N(domain=domain, trace_id=trace, tts_status=N(value=status), error_message=""))


@pytest.mark.parametrize("stop_mode,terminal,result", [
    (None, 3, "completed"), (None, 4, "completed"), ("interrupt", 4, "stopped"),
    ("interrupt_all", 4, "stopped"), ("preempt", 4, "stopped"), ("reject", 4, "completed"),
    ("interrupt", 3, "completed"), (None, 5, "failed"), (None, 7, "failed"),
    (None, 6, "failed"),
])
def test_firmware_terminal(env, stop_mode, terminal, result):
    session, clients, _ = env
    trace = "q1-tts-" + "a" * 32
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        begin(env, args={"text": "test", "_trace": trace, "_completion": writer})
        wire_trace = trace + "_145z7tKg8FcZ530DKmvZo2g"
        observe(session, trace, 4, "other")
        observe(session, wire_trace + "!", 4, "")
        for status in (1, 2):
            observe(session, wire_trace, status, "")
        if stop_mode == "preempt":
            begin(env, args={"text": "replace", "interrupt": True}, rid="replace")
        elif stop_mode:
            action = "interrupt_all" if stop_mode == "interrupt_all" else "interrupt"
            stop = begin(env, action, {"trace_id": trace}, rid="stop")
            assert clients["interrupt"].call_async.call_args.args[0].trace_id == trace
            code = 1 if stop_mode == "reject" else 0
            stop["future"].set_result(N(header=N(header=N(code=code), status=N(value=1), message="")))
            session.tick()
        assert not reader.poll()
        observe(session, wire_trace if terminal == 4 else trace, terminal,
                "" if terminal == 4 else DOMAIN)
        if terminal == 6:
            assert not reader.poll()
            session.playing[trace] = (writer, 0)
            session.tick()
        assert reader.poll() and reader.recv()["state"] == result
        assert trace not in session.playing and trace not in session.stop_requests
        assert session._hooks.fire.call_args_list == [
            call("on_speaking", {"q1_native_trace": trace}),
            call("on_idle", {"after_speech": True, "q1_native_trace": trace}),
        ]


@pytest.mark.parametrize("sequence", ["8", "28", "100"], ids=["22-chars", "23-chars", "24-chars"])
def test_firmware_trace_with_variable_suffix(env, sequence):
    session, _, _ = env
    trace = "q1-tts-" + "a" * 32
    suffix = sequence + "tEhFZ1q3qfs7LXmVt6dN1"
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        begin(env, args={"text": "test", "_trace": trace, "_completion": writer})
        observe(session, "q1-tts-" + "b" * 32 + "_" + suffix, 4, "")
        assert not reader.poll()
        observe(session, trace + "_" + suffix, 4, "")
        assert reader.poll()
        result = reader.recv()
        assert (result["trace_id"], result["state"]) == (trace, "completed")


@pytest.mark.parametrize("terminal,state", [(3, "completed"), (4, "completed"), (5, "failed")])
def test_terminal_before_play_tts_reply(env, terminal, state):
    session, clients, replies = env
    trace = "q1-tts-" + "a" * 32
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        args = {"text": "test", "_trace": trace, "_completion": writer}
        session.handle("speech", ("speak", args), time.monotonic() + 13)
        observe(session, trace, 1)
        observe(session, trace, terminal)
        assert not reader.poll()   # a queued request has not reached the firmware
        session._hooks.fire.assert_not_called()

        session.tick()
        clients["speak"].call_async.assert_called_once()
        future = session.pending["speech"]["future"]
        assert not future.done()
        observe(session, trace, terminal)
        assert reader.poll() and not replies

        future.set_result(N(header=N(header=N(code=0), status=N(value=1), message=""),
                            tts_resp=N(is_success=True, trace_id=trace)))
        session.tick()
        assert replies[-1][2]["accepted"]
        result = reader.recv()
        assert (result["trace_id"], result["state"]) == (trace, state)
        assert trace not in session.playing
        session._hooks.fire.assert_not_called()


def test_speech_hooks_track_only_latest_started_trace(env):
    session, _, _ = env
    with ExitStack() as cleanup:
        readers = {}
        for trace in ("old", "new", "queued"):
            reader, writer = mp.Pipe(duplex=False)
            cleanup.enter_context(reader)
            cleanup.enter_context(writer)
            readers[trace] = reader
            begin(env, args={"text": trace, "_trace": trace, "_completion": writer}, rid=trace)

        observe(session, "old", 1)
        observe(session, "old", 2)
        observe(session, "new", 2)  # PLAYING may be the first observed progress.
        observe(session, "old", 2)
        observe(session, "old", 4)
        observe(session, "queued", 4)
        assert readers["old"].poll() and readers["queued"].poll() and not readers["new"].poll()
        assert session._hooks.fire.call_args_list == [
            call("on_speaking", {"q1_native_trace": "old"}),
            call("on_speaking", {"q1_native_trace": "new"}),
        ]
        observe(session, "new", 1)
        observe(session, "new", 3)
        observe(session, "new", 3)
        assert readers["new"].poll() and readers["new"].recv()["state"] == "completed"
        assert session._hooks.fire.call_args_list == [
            call("on_speaking", {"q1_native_trace": "old"}),
            call("on_speaking", {"q1_native_trace": "new"}),
            call("on_idle", {"after_speech": True, "q1_native_trace": "new"}),
        ]


def test_speech_progress_is_bounded_and_expires_without_terminal(env):
    session, _, replies = env
    with ExitStack() as cleanup, patch("tts.time") as clock:
        clock.monotonic.return_value = 0
        for i in range(MAX_PLAYING + 1):
            trace = f"speech-{i}"
            reader, writer = mp.Pipe(duplex=False)
            cleanup.enter_context(reader)
            cleanup.enter_context(writer)
            item = begin(env, args={"text": trace, "_trace": trace, "_completion": writer}, rid=trace)
            if i < MAX_PLAYING:
                item["future"].set_result(N(header=N(header=N(code=0), status=N(value=1), message=""),
                                            tts_resp=N(is_success=True, trace_id=trace)))
                session.tick()
            observe(session, trace, 1)
            observe(session, trace, 2)
        assert replies[-1][2]["error"] == "busy"
        assert session._started_speech == set(session.playing)
        assert len(session._started_speech) == session._hooks.fire.call_count == MAX_PLAYING
        clock.monotonic.return_value = PLAYBACK_TIMEOUT_S
        session.tick()
        assert not session.playing and not session._started_speech
        assert session._hooks.fire.call_count == MAX_PLAYING + 1
        session._hooks.fire.assert_called_with("on_idle", {"after_speech": True,
                                                          "q1_native_trace": f"speech-{MAX_PLAYING - 1}"})


def test_speech_hooks_clear_active_trace_on_session_close(env):
    session, _, _ = env
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        item = begin(env, args={"text": "speech", "_trace": "active", "_completion": writer})
        item["future"].set_result(N(header=N(header=N(code=0), status=N(value=1), message=""),
                                    tts_resp=N(is_success=True, trace_id="active")))
        session.tick()
        session._hooks.fire.assert_not_called()  # SDK acceptance does not indicate playback.
        observe(session, "active", 1)
        session.close()
        assert reader.poll() and reader.recv()["state"] == "failed"
        assert session._hooks.fire.call_args_list == [
            call("on_speaking", {"q1_native_trace": "active"}),
            call("on_idle", {"after_speech": True, "q1_native_trace": "active"}),
        ]
        session._hooks.close.assert_called_once()


def test_speech_hooks_clear_progress_when_sdk_rejects(env):
    session, _, replies = env
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        item = begin(env, args={"text": "speech", "_trace": "active", "_completion": writer})
        observe(session, "active", 2)
        item["future"].set_result(N(header=N(header=N(code=0), status=N(value=1), message=""),
                                    tts_resp=N(is_success=False, error_message="rejected")))
        session.tick()
        assert replies[-1][2]["error"] == "vendor_rejected"
        assert reader.poll() and reader.recv()["state"] == "failed"
        assert session._hooks.fire.call_args_list == [
            call("on_speaking", {"q1_native_trace": "active"}),
            call("on_idle", {"after_speech": True, "q1_native_trace": "active"}),
        ]


@pytest.mark.parametrize("url,verify_mode", [("https://localhost:15678/", ssl.CERT_NONE),
                                             ("https://core.example", ssl.CERT_REQUIRED)])
def test_hook_sender_is_nonblocking_ordered_and_survives_failed_request(url, verify_mode):
    entered, release, completed = threading.Event(), threading.Event(), threading.Event()
    response = Mock()

    def post(request, **kwargs):
        if json.loads(request.data)["hook"] == "on_speaking":
            entered.set()
            release.wait(timeout=3)
            completed.set()
            raise OSError("Agent Core unavailable")
        return response

    with patch.dict(os.environ, AGENT_CORE_URL=url, AGENT_CORE_CA_CERT=""), \
            patch("tts.urllib.request.urlopen", side_effect=post) as send:
        sender = _HookSender()
        try:
            sender.fire("on_speaking", {"q1_native_trace": "speech"})
            assert entered.wait(timeout=1) and not completed.is_set()
            sender.fire("on_idle", {"after_speech": True, "q1_native_trace": "speech"})
            assert send.call_count == 1  # the second hook queues while the first HTTP request is blocked
        finally:
            release.set()
            sender.close()
        response.close.assert_called_once()
        assert [json.loads(c.args[0].data) for c in send.call_args_list] == [
            {"hook": "on_speaking", "params": {"q1_native_trace": "speech"}},
            {"hook": "on_idle", "params": {"after_speech": True, "q1_native_trace": "speech"}},
        ]
        for posted in send.call_args_list:
            request = posted.args[0]
            assert request.full_url == url.rstrip("/") + "/api/hooks/fire"
            assert request.method == "POST" and request.get_header("Content-type") == "application/json"
            assert posted.kwargs["timeout"] == HOOK_TIMEOUT_S
            assert posted.kwargs["context"].verify_mode == verify_mode
            assert posted.kwargs["context"].check_hostname is (verify_mode == ssl.CERT_REQUIRED)


@pytest.mark.parametrize("url", ["https://127.0.0.1:15678", "https://core.example"])
def test_hook_sender_respects_configured_ca_even_on_loopback(url):
    context = ssl.create_default_context()
    ca_file = "/run/core-ca.pem"
    with patch.dict(os.environ, AGENT_CORE_URL=url, AGENT_CORE_CA_CERT=ca_file), \
            patch("tts.ssl.create_default_context", return_value=context) as make_context, \
            patch("tts.urllib.request.urlopen") as send:
        sender = _HookSender()
        sender.fire("on_speaking", {})
        sender.close()
    make_context.assert_called_once_with(cafile=ca_file)
    assert send.call_args.kwargs["context"] is context
    assert context.check_hostname and context.verify_mode == ssl.CERT_REQUIRED


def test_hook_sender_invalid_ca_fails_closed_without_logging_sensitive_details(capsys):
    ca_file = "/private/core-ca.pem"
    with patch.dict(os.environ, AGENT_CORE_URL="https://localhost:15678", AGENT_CORE_CA_CERT=ca_file), \
            patch("tts.ssl.create_default_context", side_effect=OSError(ca_file)), \
            patch("tts.urllib.request.urlopen") as send:
        sender = _HookSender()
        sender.fire("on_speaking", {})
        sender.close()
    send.assert_not_called()
    log = capsys.readouterr().out
    assert "OSError" in log and ca_file not in log


def test_hook_sender_concurrent_first_events_start_only_one_worker():
    starting, proceed, duplicate, second_entered = [threading.Event() for _ in range(4)]
    real_start = threading.Thread.start
    started = []

    def gated_start(thread):
        if thread.name == "agent-core-hooks":
            started.append(thread)
            if len(started) > 1:
                duplicate.set()
            starting.set()
            proceed.wait(timeout=3)
        return real_start(thread)

    sender = _HookSender()

    def second_fire():
        second_entered.set()
        sender.fire("on_idle", {})

    first = threading.Thread(target=lambda: sender.fire("on_speaking", {}), daemon=True)
    second = threading.Thread(target=second_fire, daemon=True)
    with patch.dict(os.environ, AGENT_CORE_URL="https://localhost:15678", AGENT_CORE_CA_CERT=""), \
            patch.object(threading.Thread, "start", gated_start), \
            patch("tts.urllib.request.urlopen") as send:
        try:
            first.start()
            assert starting.wait(timeout=1)
            second.start()
            assert second_entered.wait(timeout=1)
            assert not duplicate.wait(timeout=0.2)
        finally:
            proceed.set()
            first.join(timeout=3)
            if second.ident is not None:
                second.join(timeout=3)
            sender.close()
        assert not first.is_alive() and not second.is_alive()
        assert len(started) == 1
        assert [json.loads(c.args[0].data)["hook"] for c in send.call_args_list] == ["on_speaking", "on_idle"]


def test_hook_sender_close_timeout_never_restarts_worker_or_accepts_late_events():
    entered, release = threading.Event(), threading.Event()

    def post(request, **kwargs):
        if json.loads(request.data)["hook"] == "on_speaking":
            entered.set()
            release.wait(timeout=3)
        return Mock()

    with patch.dict(os.environ, AGENT_CORE_URL="https://localhost:15678", AGENT_CORE_CA_CERT=""), \
            patch("tts.HOOK_TIMEOUT_S", 0.01), \
            patch("tts.urllib.request.urlopen", side_effect=post) as send:
        sender = _HookSender()
        try:
            sender.fire("on_speaking", {})
            assert entered.wait(timeout=1)
            sender.fire("on_idle", {})
            thread = sender._thread
            with patch.object(thread, "join", wraps=thread.join) as join:
                sender.close()
                assert thread.is_alive()
                sender.close()
                join.assert_called_once_with(timeout=0.02)
            sender.fire("on_speaking", {"late": True})
            assert sender._thread is thread
        finally:
            release.set()
            sender.close()
            if sender._thread is not None:
                sender._thread.join(timeout=3)
        assert [json.loads(c.args[0].data) for c in send.call_args_list] == [
            {"hook": "on_speaking", "params": {}}, {"hook": "on_idle", "params": {}},
        ]

        unopened = _HookSender()
        unopened.close()
        unopened.fire("on_speaking", {})
        assert unopened._thread is None


@pytest.mark.parametrize("replacement_rejected,state", [(False, "stopped"), (True, "completed")])
def test_preempt_before_first_progress(env, replacement_rejected, state):
    session, _, replies = env
    trace = "q1-tts-" + "b" * 32
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        first = begin(env, args={"text": "first", "_trace": trace, "_completion": writer})
        header = N(header=N(code=0), status=N(value=1), message="")
        first["future"].set_result(N(header=header, tts_resp=N(is_success=True, trace_id=trace)))
        session.tick()
        assert replies[-1][2]["accepted"] and session.active_trace is None

        replacement = begin(env, args={"text": "replace", "interrupt": True}, rid="replace")
        if replacement_rejected:
            replacement["future"].set_result(N(header=header, tts_resp=N(
                is_success=False, error_message="rejected")))
            session.tick()
            assert replies[-1][2]["error"] == "vendor_rejected"

        observe(session, trace, 4)
        assert reader.poll()
        assert reader.recv()["state"] == state


def test_rpc_and_interrupt(env):
    s, clients, replies = env
    first = begin(env)
    begin(env, args={"text": "new", "interrupt": True}, rid="b")
    assert not first["future"].done() and clients["speak"].call_async.call_args.args[0].tts_req.is_interrupted
    first["until"] = 0
    s.tick()
    assert replies[-1][2]["execution_uncertain"] and clients["speak"].call_async.call_count == 2
    clients["speak"].remove_pending_request.assert_called_once()


@pytest.mark.parametrize("method,uncertain", [("service_is_ready", False), ("call_async", True)])
def test_speech_sdk_exception_replies_and_cleans_up(env, method, uncertain):
    session, clients, replies = env
    trace = "q1-tts-" + "a" * 32
    sdk_method = getattr(clients["speak"], method)
    sdk_method.side_effect = RuntimeError("SDK disconnected")
    reader, writer = mp.Pipe(duplex=False)
    with reader, writer:
        begin(env, args={"text": "test", "_trace": trace, "_completion": writer})
        assert replies == [("reply", "a", {
            "ret": 1, "error": "sdk_error", "message": "SDK disconnected",
            "execution_uncertain": uncertain,
        })]
        assert not session.pending
        if uncertain:
            # The SDK may already have sent the request. Keep tracking playback
            # until a terminal status arrives or the playback deadline expires.
            assert not reader.poll()
            with patch("tts.time.monotonic", return_value=session.playing[trace][1]):
                session.tick()
        assert reader.poll()
        assert reader.recv()["state"] == "failed"
        assert trace not in session.playing
        sdk_method.assert_called_once()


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
            observe(s, "one", 4)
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
        action = card.dispatch("speak", {"text": "x" * MAX_TEXT_LENGTH})["action_id"]
        assert isinstance(action, SpeechAction)
        LocoCard(link).response_sent(action)
        thread.assert_not_called()
        card.response_sent(action)
        thread.assert_called_once()
        action.completion[0].close()
