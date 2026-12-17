"""Offline tests for Q5 MicPlugin XOS chat route release."""

from __future__ import annotations

import importlib.util
import sys
import threading
import types
from pathlib import Path
from unittest.mock import patch

BUNDLE = Path(__file__).resolve().parents[1] / "robotera" / "q5_bundle"


def _load_legacy_device():
    name = "q5_legacy_device_mic_test"
    if name in sys.modules:
        return sys.modules[name]

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy_action = types.ModuleType("rclpy.action")
    fake_rclpy_action.ActionClient = object
    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = object
    fake_rclpy_qos = types.ModuleType("rclpy.qos")
    for cls in ("DurabilityPolicy", "HistoryPolicy", "ReliabilityPolicy"):
        setattr(fake_rclpy_qos, cls, type(cls, (), {"RELIABLE": 1, "BEST_EFFORT": 2, "KEEP_LAST": 1, "VOLATILE": 1}))
    fake_rclpy_qos.QoSProfile = type("QoSProfile", (), {"__init__": lambda self, *a, **kw: None})

    fake_std_srvs = types.ModuleType("std_srvs")
    fake_std_srvs_srv = types.ModuleType("std_srvs.srv")
    fake_std_srvs_srv.Trigger = object

    fake_xbot = types.ModuleType("xbot_common_interfaces")
    fake_xbot_action = types.ModuleType("xbot_common_interfaces.action")
    fake_xbot_action.AudioPlay = object
    fake_xbot_srv = types.ModuleType("xbot_common_interfaces.srv")
    fake_xbot_srv.SetVolume = object

    fake_direct = types.ModuleType("legacy_direct_control")
    fake_direct.ArmControlPlugin = object

    cs_spec = importlib.util.spec_from_file_location("camera_specs", BUNDLE / "camera_specs.py")
    cs_mod = importlib.util.module_from_spec(cs_spec)
    cs_spec.loader.exec_module(cs_mod)

    stubs = {
        "audioop": sys.modules.get("audioop") or types.ModuleType("audioop"),
        "camera_specs": cs_mod,
        "rclpy": fake_rclpy,
        "rclpy.action": fake_rclpy_action,
        "rclpy.node": fake_rclpy_node,
        "rclpy.qos": fake_rclpy_qos,
        "std_srvs": fake_std_srvs,
        "std_srvs.srv": fake_std_srvs_srv,
        "xbot_common_interfaces": fake_xbot,
        "xbot_common_interfaces.action": fake_xbot_action,
        "xbot_common_interfaces.srv": fake_xbot_srv,
        "legacy_direct_control": fake_direct,
    }
    with patch.dict(sys.modules, stubs):
        spec = importlib.util.spec_from_file_location(name, BUNDLE / "legacy_device.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
        return mod


ld = _load_legacy_device()


class _FakeStdout:
    def __init__(self, closed_event: threading.Event):
        self._closed = closed_event

    def read(self, _n):
        self._closed.wait(5.0)
        return b""


class _FakeProc:
    def __init__(self):
        self.closed = threading.Event()
        self._stdout = _FakeStdout(self.closed)
        self._stderr = _FakeStdout(self.closed)

    def poll(self):
        return None

    @property
    def stdout(self):
        return self._stdout

    @property
    def stderr(self):
        return self._stderr

    def terminate(self):
        self.closed.set()

    def wait(self, timeout=None):
        del timeout

    def kill(self):
        self.closed.set()


def _make_mic(chat_route_settle_s=0.0):
    return ld.MicPlugin(
        {"device": "hw:1,0", "sample_rate_hz": 16000, "channels": 1,
         "chat_route_settle_s": chat_route_settle_s},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )


def test_boot_start_defers_without_closing_xos_chat():
    mic = _make_mic()
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p: set_calls.append(p) or (True, None)), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen") as popen:
            mic.start()
        assert set_calls == []
        sched.assert_called_once()
        popen.assert_not_called()
        assert mic._running is False
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_explicit_canvas_start_releases_xos_chat_and_starts_capture():
    mic = _make_mic(chat_route_settle_s=0.0)
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)) as wait_mock, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()) as popen:
            res = mic.dispatch("start", {})
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        wait_mock.assert_called_once()
        popen.assert_called_once()
        assert res["state"] == "running"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_boot_defer_then_explicit_start_upgrades_to_release():
    mic = _make_mic(chat_route_settle_s=0.0)
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(mic, "_schedule_retry"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()):
            mic.start()
            assert mic._running is False
            assert set_calls == []
            res = mic.dispatch("start", {})
            assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
            assert res["state"] == "running"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_explicit_start_failure_keeps_release_flag_and_schedules_retry():
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", return_value=(False, "xos busy")), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen") as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "idle"
        assert mic._release_xos_chat is True
        sched.assert_called_once()
        popen.assert_not_called()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_stop_during_xos_wait_cancels_pending_capture():
    mic = _make_mic(chat_route_settle_s=0.0)
    entered_wait = threading.Event()
    proceed_wait = threading.Event()

    def slow_wait(_base, _wanted, _timeout, cancel_event=None):
        del cancel_event
        entered_wait.set()
        proceed_wait.wait(2.0)
        return True, None

    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", side_effect=slow_wait), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld.subprocess, "Popen") as popen:
            t = threading.Thread(target=lambda: mic.dispatch("start", {}))
            t.start()
            assert entered_wait.wait(2.0)
            mic.stop()
            proceed_wait.set()
            t.join(timeout=2.0)
            assert not t.is_alive()
            popen.assert_not_called()
            assert mic._running is False
    finally:
        proceed_wait.set()


def test_xos_chat_wait_aborts_early_when_cancelled():
    ev = threading.Event()
    calls = {"n": 0}

    def fake_is_on(_base):
        calls["n"] += 1
        ev.set()
        return True, None

    with patch.object(ld, "_q5_xos_chat_is_on", side_effect=fake_is_on):
        ok, err = ld._q5_xos_chat_wait("http://192.168.8.100:1888", False, timeout=8.0, cancel_event=ev)
    assert ok is False
    assert "cancelled" in err
    assert calls["n"] == 1


def test_retry_after_stop_does_not_resurrect_mic_or_close_xos_chat():
    mic = _make_mic(chat_route_settle_s=0.0)
    mic._wanted = False
    mic._release_xos_chat = False
    with patch.object(ld, "_q5_xos_chat_is_on") as query, \
         patch.object(ld, "_q5_xos_chat_set") as setter, \
         patch.object(ld.subprocess, "Popen") as popen:
        mic.start(release_xos_chat=True, _from_retry=True)
    query.assert_not_called()
    setter.assert_not_called()
    popen.assert_not_called()
    assert mic._running is False


def test_pump_eof_clears_running_and_schedules_retry():
    mic = _make_mic(chat_route_settle_s=0.0)
    proc = _FakeProc()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", return_value=proc):
            res = mic.dispatch("start", {})
            assert res["state"] == "running"
            proc.closed.set()
            mic._thread.join(timeout=2.0)
        assert mic._running is False
        assert mic._process is None
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_start_from_under_xos_chat_lock_does_not_deadlock():
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with ld._Q5_XOS_CHAT_LOCK:
            with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
                 patch.object(ld, "_stop_remote_mic_capture"), \
                 patch.object(ld, "_raise_if_remote_process_exited"), \
                 patch.object(ld.subprocess, "Popen", return_value=_FakeProc()):
                mic.start()
        assert mic._running is True
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_startup_exit_failure_cleans_up_and_schedules_retry():
    mic = _make_mic(chat_route_settle_s=0.0)
    proc = _FakeProc()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited", side_effect=RuntimeError("snd_pcm_open failed: -16")), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", return_value=proc) as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "idle"
        assert popen.call_count == 1
        assert proc.closed.is_set()
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_popen_oserror_schedules_fallback_retry():
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", side_effect=OSError("spawn failed")) as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "idle"
        assert popen.call_count == 1
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_stop_active_mic_plugin_preserves_release_intent_across_audio_handoff():
    mic = _make_mic(chat_route_settle_s=0.0)
    mic._release_xos_chat = True
    try:
        with patch.object(ld, "_Q5_MIC_PLUGIN", mic), \
             patch.object(ld, "_stop_remote_mic_capture"):
            ld._stop_active_mic_plugin()
        assert mic._wanted is False
        assert mic._release_xos_chat is True
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_thread_reattempts_explicit_xos_release():
    mic = _make_mic(chat_route_settle_s=0.0)
    mic._wanted = True
    mic._release_xos_chat = True
    calls = []

    def fake_start(*, release_xos_chat=False, _from_retry=False):
        calls.append((release_xos_chat, _from_retry))
        mic._running = True

    mic._retry_wakeup.wait = lambda _t=None: False
    with patch.object(ld, "_q5_xos_chat_is_on") as chat_on, \
         patch.object(mic, "start", side_effect=fake_start):
        mic._retry_after_chat_releases()
    chat_on.assert_not_called()
    assert calls == [(False, True)]

    mic2 = _make_mic(chat_route_settle_s=0.0)
    mic2._wanted = True
    mic2._release_xos_chat = True
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()):
            mic2.start(_from_retry=True)
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        assert mic2._running is True
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic2.stop()


def test_retry_passive_defer_does_not_spam_log(capsys):
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)) as chat_on, \
             patch.object(ld, "_q5_xos_chat_set") as chat_set, \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen") as popen:
            mic.start()
            mic.start(_from_retry=True)
            mic.start(_from_retry=True)
        assert chat_on.call_count == 3
        chat_set.assert_not_called()
        popen.assert_not_called()
        assert sched.call_count == 3
        out = capsys.readouterr().out
        assert out.count("capture deferred while XOS chat owns the audio route") == 1
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_thread_exits_clearing_handle_without_clearing_cancel_event():
    mic = _make_mic(chat_route_settle_s=0.0)
    mic._wanted = False
    mic._retry_thread = threading.current_thread()
    mic._cancel_event.set()
    mic._retry_wakeup.wait = lambda _t=None: True

    mic._retry_after_chat_releases()

    assert mic._retry_thread is None
    assert mic._cancel_event.is_set() is True


def test_stop_during_popen_terminates_reaps_and_stops_remote_capture():
    mic = _make_mic(chat_route_settle_s=0.0)
    stop_remote_calls = []

    class _CountingProc(_FakeProc):
        def __init__(self):
            super().__init__()
            self.waited = False

        def wait(self, timeout=None):
            del timeout
            self.waited = True

    proc = _CountingProc()

    def stop_on_popen(*_a, **_kw):
        with patch.object(ld, "_stop_remote_mic_capture", side_effect=lambda: stop_remote_calls.append("inner")):
            mic.stop()
        return proc

    with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
         patch.object(ld, "_stop_remote_mic_capture", side_effect=lambda: stop_remote_calls.append("outer")), \
         patch.object(ld.subprocess, "Popen", side_effect=stop_on_popen):
        mic.dispatch("start", {})

    assert proc.closed.is_set()
    assert proc.waited is True
    assert stop_remote_calls == ["inner", "outer"]


def test_stop_cancels_start_blocked_on_global_xos_chat_lock():
    mic = _make_mic(chat_route_settle_s=0.0)
    worker = None
    real_lock = ld._Q5_XOS_CHAT_LOCK
    waiting_on_lock = threading.Event()

    class _SignalingLockProxy:
        def acquire(self, blocking=True, timeout=-1):
            waiting_on_lock.set()
            return real_lock.acquire(blocking=blocking, timeout=timeout)

        def release(self):
            real_lock.release()

        def __enter__(self):
            self.acquire()
            return self

        def __exit__(self, exc_type, exc, tb):
            self.release()

    with patch.object(ld, "_Q5_XOS_CHAT_LOCK", _SignalingLockProxy()), \
         patch.object(ld, "_q5_xos_chat_is_on") as chat_on, \
         patch.object(ld, "_q5_xos_chat_set") as chat_set, \
         patch.object(ld, "_stop_remote_mic_capture"), \
         patch.object(ld.subprocess, "Popen") as popen:
        real_lock.acquire()
        try:
            worker = threading.Thread(target=mic.dispatch, args=("start", {}), daemon=True)
            worker.start()
            assert waiting_on_lock.wait(2.0)
            assert mic._wanted is True
            mic.stop()
        finally:
            real_lock.release()

        worker.join(timeout=2.0)
        assert not worker.is_alive()

    assert mic._running is False
    assert mic._wanted is False
    assert mic._cancel_event.is_set() is True
    assert chat_on.call_count == 0
    assert chat_set.call_count == 0
    assert popen.call_count == 0


def test_default_chat_route_settle_is_zero():
    mic = ld.MicPlugin(
        {"device": "hw:1,0", "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )
    assert mic._chat_route_settle == 0.0


def test_alsa_mic_command_compiles_with_ebusy_retry_and_shell_cleans_pid():
    script = ld._q5_alsa_mic_command("plughw:2,0", 16000, 1, open_retry_s=6.0)
    compile(script, "<q5_alsa_mic_command>", "exec")
    assert "rc != -16" in script
    assert "time.sleep(0.1)" in script

    shell = ld._q5_mic_capture_shell("true")
    assert "grep -aq '^q5_mic_capture'" in shell
    assert 'test "$pid" != "$$"' in shell
    assert shell.index("kill ") < shell.index('echo $$ > "$pidfile"')


def test_mic_caches_discovered_device_and_invalidates_on_failure():
    mic = ld.MicPlugin(
        {"device": "auto", "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", return_value="plughw:2,0") as finder, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc()):
            assert mic.dispatch("start", {})["state"] == "running"
            mic.stop()
            assert mic.dispatch("start", {})["state"] == "running"
        assert finder.call_count == 1

        # A capture startup failure invalidates the cached device so the next start re-probes.
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", return_value="plughw:3,0") as finder2, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited", side_effect=RuntimeError("boom")), \
             patch.object(mic, "_schedule_retry"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc()):
            mic.stop()
            assert mic.dispatch("start", {})["state"] == "idle"
        assert finder2.call_count == 0
        assert mic._resolved_device is None

        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", return_value="plughw:3,0") as finder3, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc()):
            assert mic.dispatch("start", {})["state"] == "running"
        assert finder3.call_count == 1
        assert mic._resolved_device == "plughw:3,0"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_start_defers_when_xos_chat_lock_held_by_another_thread():
    mic = ld.MicPlugin(
        {"device": "hw:1,0", "sample_rate_hz": 16000, "channels": 1, "chat_lock_timeout_s": 0.15},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )
    acquired = threading.Event()
    release_holder = threading.Event()

    def hold_lock():
        with ld._Q5_XOS_CHAT_LOCK:
            acquired.set()
            release_holder.wait(5.0)

    holder = threading.Thread(target=hold_lock, daemon=True)
    holder.start()
    assert acquired.wait(2.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on") as chat_on, \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen") as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "idle"
        sched.assert_called_once()
        chat_on.assert_not_called()
        popen.assert_not_called()
    finally:
        release_holder.set()
        holder.join(timeout=2.0)
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_xos_chat_lock_released_before_device_probe_and_popen():
    mic = ld.MicPlugin(
        {"device": "auto", "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )

    def lock_is_free() -> bool:
        result = {"free": False}

        def probe():
            got = ld._Q5_XOS_CHAT_LOCK.acquire(blocking=False)
            result["free"] = got
            if got:
                ld._Q5_XOS_CHAT_LOCK.release()

        t = threading.Thread(target=probe)
        t.start()
        t.join(timeout=2.0)
        return result["free"]

    probe_free = []
    popen_free = []

    def fake_find():
        probe_free.append(lock_is_free())
        return "plughw:2,0"

    def fake_popen(*_a, **_kw):
        popen_free.append(lock_is_free())
        return _FakeProc()

    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", side_effect=fake_find), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=fake_popen):
            assert mic.dispatch("start", {})["state"] == "running"
        assert probe_free == [True]
        assert popen_free == [True]
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_failure_logs_once_and_stop_cancellation_is_silent(capsys):
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", return_value=(False, "xos busy")), \
             patch.object(mic, "_schedule_retry"), \
             patch.object(ld.subprocess, "Popen"):
            mic.dispatch("start", {})
            mic.start(_from_retry=True)
            mic.start(_from_retry=True)
        out = capsys.readouterr().out
        assert out.count("releasing XOS chat audio route") == 1
        assert out.count("XOS chat did not release audio route: xos busy") == 1

        entered_wait = threading.Event()
        release_wait = threading.Event()

        def cancelled_wait(_base, _wanted, _timeout, cancel_event=None):
            del cancel_event
            entered_wait.set()
            release_wait.wait(2.0)
            return False, "XOS chat wait cancelled"

        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", side_effect=cancelled_wait), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld.subprocess, "Popen"):
            t = threading.Thread(target=lambda: mic.dispatch("start", {}))
            t.start()
            assert entered_wait.wait(2.0)
            mic.stop()
            release_wait.set()
            t.join(timeout=2.0)
        out2 = capsys.readouterr().out
        assert "did not release audio route" not in out2
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_release_latch_clears_after_running():
    mic = _make_mic(chat_route_settle_s=0.0)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()):
            res = mic.dispatch("start", {})
        assert res["state"] == "running"
        assert mic._release_xos_chat is False
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_xos_json_request_handles_non_dict_body():
    class _FakeResp:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def read(self):
            return b"[]"

    with patch.object(ld.urllib.request, "urlopen", return_value=_FakeResp()):
        chat_on, err = ld._q5_xos_chat_is_on("http://192.168.8.100:1888")
    assert chat_on is None
    assert "non-object JSON" in err


def test_tool_description_documents_xos_chat_release():
    mic = _make_mic(chat_route_settle_s=0.0)
    desc = mic.get_tool()["description"].lower()
    assert "xos voice chat" in desc
    assert "project start" in desc
