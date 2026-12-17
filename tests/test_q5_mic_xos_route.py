"""Offline tests for Q5 MicPlugin XOS chat route release."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
import threading
import time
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
    def __init__(self, closed_event: threading.Event, first_frame: bool = False,
                 frame_ready: threading.Event | None = None, static_bytes: bytes | None = None):
        self._closed = closed_event
        self._first_frame = first_frame
        self._frame_ready = frame_ready
        self._static_bytes = static_bytes
        self.stream_closed = False

    def read(self, _n=-1):
        if self._static_bytes is not None:
            data = self._static_bytes
            self._static_bytes = b""
            return data
        if self._first_frame:
            self._first_frame = False
            if self._frame_ready is not None:
                while not self._frame_ready.wait(0.05):
                    if self._closed.is_set():
                        return b""
            if not self._closed.is_set():
                return b"\x01\x00" * 1600
        self._closed.wait(5.0)
        return b""

    def close(self):
        self.stream_closed = True


class _FakeProc:
    def __init__(self, first_frame: bool = False, frame_ready: threading.Event | None = None,
                 stderr_bytes: bytes | None = None):
        self.closed = threading.Event()
        self._stdout = _FakeStdout(self.closed, first_frame=first_frame, frame_ready=frame_ready)
        self._stderr = _FakeStdout(self.closed, static_bytes=stderr_bytes)

    def poll(self):
        return 1 if self.closed.is_set() else None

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


def _make_mic():
    return ld.MicPlugin(
        {"device": "hw:1,0", "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )


def _wait_for_first_frame(mic, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        info = mic.dispatch("info", {})
        if info["state"] == "running" and info["frames_sent"] >= 1:
            return info
        time.sleep(0.01)
    return mic.dispatch("info", {})


def test_boot_start_defers_without_closing_xos_chat():
    mic = _make_mic()
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p, **_kw: set_calls.append(p) or (True, None)), \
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
    mic = _make_mic()
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p, **_kw: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)) as wait_mock, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc(first_frame=True)) as popen:
            res = mic.dispatch("start", {})
            assert res["state"] in ("loading", "running")
            info = _wait_for_first_frame(mic)
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        wait_mock.assert_called_once()
        popen.assert_called_once()
        assert info["state"] == "running"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_boot_defer_then_explicit_start_upgrades_to_release():
    mic = _make_mic()
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p, **_kw: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(mic, "_schedule_retry"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc(first_frame=True)):
            mic.start()
            assert mic._running is False
            assert set_calls == []
            res = mic.dispatch("start", {})
            assert res["state"] in ("loading", "running")
            info = _wait_for_first_frame(mic)
            assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
            assert info["state"] == "running"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_explicit_start_failure_keeps_release_flag_and_schedules_retry():
    mic = _make_mic()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", return_value=(False, "xos busy")), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen") as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "error"
        assert "xos busy" in res["message"]
        assert mic._release_xos_chat is True
        sched.assert_called_once()
        popen.assert_not_called()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_stop_during_xos_wait_cancels_pending_capture():
    mic = _make_mic()
    entered_wait = threading.Event()
    proceed_wait = threading.Event()

    def slow_wait(_base, _wanted, _timeout, cancel_event=None, **_kw):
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
    mic = _make_mic()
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
    mic = _make_mic()
    proc = _FakeProc()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", return_value=proc):
            res = mic.dispatch("start", {})
            assert res["state"] == "loading"
            proc.closed.set()
            mic._thread.join(timeout=2.0)
        assert mic._running is False
        assert mic._process is None
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_start_from_under_xos_chat_lock_does_not_deadlock():
    mic = _make_mic()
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
    mic = _make_mic()
    proc = _FakeProc()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited", side_effect=RuntimeError("snd_pcm_open failed: -16")), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", return_value=proc) as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "error"
        assert "-16" in res["message"]
        assert popen.call_count == 1
        assert proc.closed.is_set()
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_popen_oserror_schedules_fallback_retry():
    mic = _make_mic()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", side_effect=OSError("spawn failed")) as popen:
            res = mic.dispatch("start", {})
        assert res["state"] == "error"
        assert "spawn failed" in res["message"]
        assert popen.call_count == 1
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_stop_active_mic_plugin_preserves_release_intent_across_audio_handoff():
    mic = _make_mic()
    try:
        with patch.object(ld, "_Q5_MIC_PLUGIN", mic), \
             patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc(first_frame=True)):
            mic.dispatch("start", {})
            assert _wait_for_first_frame(mic)["state"] == "running"
            ld._stop_active_mic_plugin()
        assert mic._wanted is False
        assert mic._paused_for_audio is True
        assert mic._release_xos_chat is True
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_thread_reattempts_explicit_xos_release():
    mic = _make_mic()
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

    mic2 = _make_mic()
    mic2._wanted = True
    mic2._release_xos_chat = True
    set_calls = []
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(True, None)), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p, **_kw: set_calls.append(p) or (True, None)), \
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
    mic = _make_mic()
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
    mic = _make_mic()
    mic._wanted = False
    mic._retry_thread = threading.current_thread()
    mic._cancel_event.set()
    mic._retry_wakeup.wait = lambda _t=None: True

    mic._retry_after_chat_releases()

    assert mic._retry_thread is None
    assert mic._cancel_event.is_set() is True


def test_stop_during_popen_terminates_reaps_and_stops_remote_capture():
    mic = _make_mic()
    stop_remote_calls = []

    class _CountingProc(_FakeProc):
        def __init__(self):
            super().__init__()
            self.waited = False

        def wait(self, timeout=None):
            del timeout
            self.waited = True

    proc = _CountingProc()
    in_check = threading.Event()
    stop_called = threading.Event()

    def concurrent_stop(*_a, **_kw):
        in_check.set()
        assert stop_called.wait(2.0)
        deadline = time.monotonic() + 1.0
        while mic._wanted and time.monotonic() < deadline:
            time.sleep(0.005)

    def run_stop():
        assert in_check.wait(2.0)
        stop_called.set()
        mic.stop()

    stopper = threading.Thread(target=run_stop)
    with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
         patch.object(ld, "_stop_remote_mic_capture", side_effect=lambda *_a, **_kw: stop_remote_calls.append("stop")), \
         patch.object(ld, "_raise_if_remote_process_exited", side_effect=concurrent_stop), \
         patch.object(ld.subprocess, "Popen", return_value=proc):
        stopper.start()
        mic.dispatch("start", {})
        stopper.join(timeout=2.0)

    assert proc.closed.is_set()
    assert proc.waited is True
    assert len(stop_remote_calls) == 2


def test_stop_cancels_start_blocked_on_global_xos_chat_lock():
    mic = _make_mic()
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
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc(first_frame=True)):
            assert mic.dispatch("start", {})["state"] in ("loading", "running")
            assert _wait_for_first_frame(mic)["state"] == "running"
            mic.stop()
            assert mic.dispatch("start", {})["state"] in ("loading", "running")
            assert _wait_for_first_frame(mic)["state"] == "running"
        assert finder.call_count == 1

        # A capture startup failure invalidates the cached device so the next start re-probes.
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", return_value="plughw:3,0") as finder2, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited", side_effect=RuntimeError("boom")), \
             patch.object(mic, "_schedule_retry"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc()):
            mic.stop()
            assert mic.dispatch("start", {})["state"] == "error"
        assert finder2.call_count == 0
        assert mic._resolved_device is None

        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_find_remote_mic_device", return_value="plughw:3,0") as finder3, \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *a, **kw: _FakeProc(first_frame=True)):
            assert mic.dispatch("start", {})["state"] in ("loading", "running")
            assert _wait_for_first_frame(mic)["state"] == "running"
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
        assert res["state"] == "loading"
        assert "busy" in res["message"].lower()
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

    def fake_find(*_a, **_kw):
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
            assert mic.dispatch("start", {})["state"] in ("loading", "running")
        assert probe_free == [True]
        assert popen_free == [True]
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_failure_logs_once_and_stop_cancellation_is_silent(capsys):
    mic = _make_mic()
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

        def cancelled_wait(_base, _wanted, _timeout, cancel_event=None, **_kw):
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
    mic = _make_mic()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc(first_frame=True)):
            res = mic.dispatch("start", {})
            assert res["state"] in ("loading", "running")
            assert _wait_for_first_frame(mic)["state"] == "running"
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
    mic = _make_mic()
    desc = mic.get_tool()["description"].lower()
    assert "xos voice chat" in desc
    assert "project start" in desc


def test_retry_tick_skips_while_explicit_start_is_in_flight():
    mic = ld.MicPlugin(
        {"device": "auto", "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )
    in_probe = threading.Event()
    release_probe = threading.Event()

    def slow_find(*_a, **_kw):
        in_probe.set()
        release_probe.wait(2.0)
        return "plughw:2,0"

    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)) as chat_on, \
             patch.object(ld, "_find_remote_mic_device", side_effect=slow_find), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()) as popen:
            worker = threading.Thread(target=mic.dispatch, args=("start", {}))
            worker.start()
            assert in_probe.wait(2.0)
            mic.start(_from_retry=True)
            release_probe.set()
            worker.join(timeout=2.0)
        assert chat_on.call_count == 1
        assert popen.call_count == 1
    finally:
        release_probe.set()
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_concurrent_explicit_starts_serialize_spawn_without_leaking_process():
    mic = _make_mic()
    probes = {"n": 0}
    procs = []
    # First explicit start enters _spawn_lock inside Popen, second explicit start
    # bumps generation and blocks until _spawn_lock releases; only one active proc survives.
    in_popen_1 = threading.Event()
    release_popen_1 = threading.Event()

    def gated_popen(*_a, **_kw):
        probes["n"] += 1
        p = _FakeProc(first_frame=True)
        procs.append(p)
        if probes["n"] == 1:
            in_popen_1.set()
            release_popen_1.wait(2.0)
        return p

    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=gated_popen):
            t1 = threading.Thread(target=mic.dispatch, args=("start", {}))
            t1.start()
            assert in_popen_1.wait(2.0)
            t2 = threading.Thread(target=mic.dispatch, args=("start", {}))
            t2.start()
            deadline = time.monotonic() + 1.0
            while mic._generation < 2 and time.monotonic() < deadline:
                time.sleep(0.005)
            release_popen_1.set()
            t1.join(timeout=2.0)
            t2.join(timeout=2.0)
        assert not t1.is_alive() and not t2.is_alive()
        assert len(procs) == 2
        assert procs[0].closed.is_set()
        assert mic._process is procs[1]
        assert not procs[1].closed.is_set()
    finally:
        release_popen_1.set()
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_dispatch_reports_loading_until_first_frame_then_running(capsys):
    mic = _make_mic()
    frame_ready = threading.Event()
    proc = _FakeProc(first_frame=True, frame_ready=frame_ready)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=proc):
            res = mic.dispatch("start", {})
            assert res["state"] == "loading"
            assert "waiting" in res["message"]
            frame_ready.set()
            info = _wait_for_first_frame(mic)
        assert info["state"] == "running"
        assert info["frames_sent"] >= 1
        assert "message" not in info
        out = capsys.readouterr().out
        assert "capture starting on device" in out
        assert "capture active from device" in out
    finally:
        frame_ready.set()
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_xos_chat_wait_clamps_request_timeout_and_mic_budget_under_30s():
    seen_timeouts = []

    def fake_is_on(_base, timeout=10.0):
        seen_timeouts.append(timeout)
        return True, None

    with patch.object(ld, "_q5_xos_chat_is_on", side_effect=fake_is_on):
        ok, _ = ld._q5_xos_chat_wait(
            "http://192.168.8.100:1888", False, timeout=0.6, request_timeout=5.0
        )
    assert ok is False
    assert seen_timeouts and all(t <= 0.6 for t in seen_timeouts)

    mic = _make_mic()
    worst_case_s = (
        mic._chat_lock_timeout
        + 2 * mic._chat_request_timeout
        + mic._chat_poll_timeout
        + mic._device_probe_timeout
    )
    assert worst_case_s < 25.0


def test_log_status_once_dedupes_alternating_keys(capsys):
    mic = _make_mic()
    mic._log_status_once("deferred_xos_chat", "[MicPlugin] deferred")
    mic._log_status_once(("capture_unavailable", "e1"), "[MicPlugin] err1")
    mic._log_status_once("deferred_xos_chat", "[MicPlugin] deferred")
    mic._log_status_once(("capture_unavailable", "e1"), "[MicPlugin] err1")
    out = capsys.readouterr().out
    assert out.count("[MicPlugin] deferred") == 1
    assert out.count("[MicPlugin] err1") == 1


def test_stop_capture_closes_streams_and_reaps_killed_process():
    mic = _make_mic()

    class _StubbornProc(_FakeProc):
        def __init__(self):
            super().__init__()
            self.wait_calls = 0
            self.killed = False

        def wait(self, timeout=None):
            del timeout
            self.wait_calls += 1
            if self.wait_calls == 1:
                raise subprocess.TimeoutExpired(cmd="ssh", timeout=1)

        def kill(self):
            self.killed = True
            super().kill()

    proc = _StubbornProc()
    mic._process = proc
    mic._running = True
    with patch.object(ld, "_stop_remote_mic_capture"):
        mic.stop()
    assert proc.killed is True
    assert proc.wait_calls == 2
    assert proc.stdout.stream_closed is True
    assert proc.stderr.stream_closed is True


def test_release_route_skips_quit_chat_if_already_cancelled():
    mic = _make_mic()
    mic._cancel_event.set()
    with patch.object(ld, "_q5_xos_chat_set") as setter:
        ok, err = mic._release_xos_chat_route()
    assert ok is False
    assert "cancelled" in err
    setter.assert_not_called()


def test_retry_thread_survives_unexpected_start_exception(capsys):
    mic = _make_mic()
    mic._wanted = True
    calls = {"n": 0}

    def flaky_start(*, release_xos_chat=False, _from_retry=False):
        del release_xos_chat, _from_retry
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("transient glitch")
        mic._running = True

    mic._retry_wakeup.wait = lambda _t=None: False
    with patch.object(mic, "start", side_effect=flaky_start):
        mic._retry_after_chat_releases()
    assert calls["n"] == 2
    assert "retry tick failed: transient glitch" in capsys.readouterr().out


def test_pump_eof_logs_stderr_and_reports_error_state(capsys):
    mic = _make_mic()
    proc = _FakeProc(stderr_bytes=b"RuntimeError: snd_pcm_open(plughw:2,0) failed: -16")
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(mic, "_schedule_retry") as sched, \
             patch.object(ld.subprocess, "Popen", return_value=proc):
            res = mic.dispatch("start", {})
            assert res["state"] == "loading"
            proc.closed.set()
            mic._thread.join(timeout=2.0)
        info = mic.dispatch("info", {})
        assert info["state"] == "error"
        assert "snd_pcm_open(plughw:2,0) failed: -16" in info["message"]
        assert "snd_pcm_open(plughw:2,0) failed: -16" in capsys.readouterr().out
        sched.assert_called_once()
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_explicit_start_while_already_running_does_not_leak_release_latch():
    mic = _make_mic()
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc(first_frame=True)):
            mic.start()
            assert _wait_for_first_frame(mic)["state"] == "running"
            assert mic._release_xos_chat is False
            res = mic.dispatch("start", {})
        assert res["state"] == "running"
        assert mic._release_xos_chat is False
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_explicit_start_preempts_stalled_loading_boot_capture():
    mic = _make_mic()
    stalled_proc = _FakeProc(first_frame=False)
    fresh_proc = _FakeProc(first_frame=True)
    set_calls = []
    procs = [stalled_proc, fresh_proc]
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", side_effect=[(False, None), (True, None)]), \
             patch.object(ld, "_q5_xos_chat_set", side_effect=lambda b, p, **_kw: set_calls.append(p) or (True, None)), \
             patch.object(ld, "_q5_xos_chat_wait", return_value=(True, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *_a, **_kw: procs.pop(0)):
            mic.start()
            assert mic.dispatch("info", {})["state"] == "loading"
            res = mic.dispatch("start", {})
            assert res["state"] in ("loading", "running")
            info = _wait_for_first_frame(mic)
        assert stalled_proc.closed.is_set()
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        assert info["state"] == "running"
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_audio_handoff_pause_resume_respects_user_stop():
    mic = _make_mic()
    try:
        with patch.object(ld, "_Q5_MIC_PLUGIN", mic), \
             patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *_a, **_kw: _FakeProc(first_frame=True)):
            mic.dispatch("start", {})
            assert _wait_for_first_frame(mic)["state"] == "running"
            ld._stop_active_mic_plugin()
            assert mic._running is False
            ld._start_active_mic_plugin()
            assert _wait_for_first_frame(mic)["state"] == "running"

            # If user explicitly stops mic while paused for audio, resume does not resurrect it.
            ld._stop_active_mic_plugin()
            mic.stop()
            ld._start_active_mic_plugin()
            assert mic._wanted is False
            assert mic._running is False
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_stop_does_not_hold_self_lock_during_remote_cleanup():
    mic = _make_mic()
    in_remote_stop = threading.Event()
    release_remote_stop = threading.Event()

    def slow_remote_stop(*_a, **_kw):
        in_remote_stop.set()
        release_remote_stop.wait(2.0)

    info_done = threading.Event()
    info_result = {}

    def call_stop():
        with patch.object(ld, "_stop_remote_mic_capture", side_effect=slow_remote_stop):
            mic.stop()

    stopper = threading.Thread(target=call_stop)
    stopper.start()
    try:
        assert in_remote_stop.wait(2.0)
        reader = threading.Thread(
            target=lambda: (info_result.update(mic.dispatch("info", {})), info_done.set())
        )
        reader.start()
        assert info_done.wait(0.5)
        assert info_result["state"] == "idle"
    finally:
        release_remote_stop.set()
        stopper.join(timeout=2.0)


def test_stop_joins_pump_and_stale_pump_cannot_increment_new_session_frames():
    mic = _make_mic()
    old_chunk_ready = threading.Event()
    old_proc = _FakeProc(first_frame=True, frame_ready=old_chunk_ready)
    new_proc = _FakeProc(first_frame=False)
    procs = [old_proc, new_proc]
    published = threading.Event()
    allow_publish_return = threading.Event()

    def blocking_publish(_chunk):
        published.set()
        allow_publish_return.wait(2.0)

    mic._client = types.SimpleNamespace(publish_audio=blocking_publish)
    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited"), \
             patch.object(ld.subprocess, "Popen", side_effect=lambda *_a, **_kw: procs.pop(0)):
            mic.dispatch("start", {})
            old_chunk_ready.set()
            assert published.wait(2.0)
            stop_thread = threading.Thread(target=mic.stop)
            stop_thread.start()
            stop_thread.join(timeout=0.3)
            # stop() joined up to 0.5s while publish was still blocked; unblock publish now.
            allow_publish_return.set()
            stop_thread.join(timeout=2.0)
            mic._thread = None  # ensure old thread finished cleanly
            res = mic.dispatch("start", {})
            time.sleep(0.05)
        assert res["state"] == "loading"
        assert mic._frames_sent == 0
    finally:
        old_chunk_ready.set()
        allow_publish_return.set()
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()
