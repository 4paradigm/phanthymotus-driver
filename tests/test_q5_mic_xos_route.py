"""Offline behavior tests for Q5 MicPlugin XOS chat route release."""

from __future__ import annotations

from contextlib import ExitStack, contextmanager
import importlib.util
import inspect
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
    ssh_spec = importlib.util.spec_from_file_location("q5_ssh", BUNDLE / "q5_ssh.py")
    ssh_mod = importlib.util.module_from_spec(ssh_spec)
    ssh_spec.loader.exec_module(ssh_mod)

    stubs = {
        "audioop": sys.modules.get("audioop") or types.ModuleType("audioop"),
        "camera_specs": cs_mod,
        "q5_ssh": ssh_mod,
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


class _FakeStream:
    def __init__(self, closed: threading.Event, first_frame: bool = False,
                 frame_ready: threading.Event | None = None, static_bytes: bytes | None = None):
        self._closed = closed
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
        self.stdout = _FakeStream(self.closed, first_frame=first_frame, frame_ready=frame_ready)
        self.stderr = _FakeStream(self.closed, static_bytes=stderr_bytes)

    def poll(self):
        return 1 if self.closed.is_set() else None

    def terminate(self):
        self.closed.set()

    def wait(self, timeout=None):
        del timeout

    def kill(self):
        self.closed.set()


def _make_mic(device: str = "hw:1,0"):
    return ld.MicPlugin(
        {"device": device, "sample_rate_hz": 16000, "channels": 1},
        "q5", None, types.SimpleNamespace(publish_audio=lambda _c: None),
    )


def _wait_running(mic, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        info = mic.dispatch("info", {})
        if info["state"] == "running" and info["frames_sent"] >= 1:
            return info
        time.sleep(0.01)
    return mic.dispatch("info", {})


@contextmanager
def _mic_env(mic, **overrides):
    defaults = {
        "_q5_xos_chat_is_on": {"return_value": (False, None)},
        "_q5_xos_chat_set": {"return_value": (True, None)},
        "_q5_xos_chat_wait": {"return_value": (True, None)},
        "_stop_remote_mic_capture": {},
        "_raise_if_remote_process_exited": {},
        "Popen": {"side_effect": lambda *_a, **_kw: _FakeProc(first_frame=True)},
    }
    defaults.update(overrides)
    mocks = {}
    with ExitStack() as stack:
        for name, kw in defaults.items():
            if kw is None:
                continue
            target = ld.subprocess if name == "Popen" else ld
            mocks[name] = stack.enter_context(patch.object(target, name, **kw))
        try:
            yield mocks
        finally:
            mic.dispatch("stop", {})


def test_boot_start_defers_without_closing_xos_chat():
    mic = _make_mic()
    with _mic_env(mic, _q5_xos_chat_is_on={"return_value": (True, None)}) as m, \
         patch.object(mic, "_schedule_retry") as sched:
        mic.start()
        assert mic.dispatch("info", {})["state"] == "loading"
        m["_q5_xos_chat_set"].assert_not_called()
        m["Popen"].assert_not_called()
        sched.assert_called_once()


def test_explicit_canvas_start_and_upgrade_from_boot_defer():
    mic = _make_mic()
    set_calls = []
    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"return_value": (True, None)},
        _q5_xos_chat_set={"side_effect": lambda _b, p, **_kw: set_calls.append(p) or (True, None)},
    ) as m, patch.object(mic, "_schedule_retry"):
        mic.start()
        assert mic.dispatch("info", {})["state"] == "loading"
        assert set_calls == []
        res = mic.dispatch("start", {})
        assert res["state"] in ("loading", "running")
        assert _wait_running(mic)["state"] == "running"
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        m["_q5_xos_chat_wait"].assert_called_once()
        m["Popen"].assert_called_once()


def test_explicit_start_failure_keeps_release_intent_and_reports_error():
    mic = _make_mic()
    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"return_value": (True, None)},
        _q5_xos_chat_set={"return_value": (False, "xos busy")},
    ) as m, patch.object(mic, "_schedule_retry") as sched:
        res = mic.dispatch("start", {})
        assert res["state"] == "error"
        assert "xos busy" in res["message"]
        m["Popen"].assert_not_called()
        sched.assert_called_once()
        # A retry tick still carries explicit release intent until capture succeeds.
        m["_q5_xos_chat_set"].return_value = (True, None)
        mic.start(_from_retry=True)
        assert _wait_running(mic)["state"] == "running"


def test_stop_during_xos_wait_cancels_pending_capture():
    mic = _make_mic()
    entered, proceed = threading.Event(), threading.Event()

    def slow_wait(_base, _wanted, _timeout, cancel_event=None, **_kw):
        del cancel_event
        entered.set()
        proceed.wait(2.0)
        return True, None

    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"return_value": (True, None)},
        _q5_xos_chat_wait={"side_effect": slow_wait},
    ) as m:
        t = threading.Thread(target=mic.dispatch, args=("start", {}))
        t.start()
        assert entered.wait(2.0)
        assert mic.dispatch("stop", {})["state"] == "idle"
        proceed.set()
        t.join(timeout=2.0)
        assert not t.is_alive()
        m["Popen"].assert_not_called()


def test_xos_chat_wait_cancel_and_timeout_budget():
    ev = threading.Event()
    calls = {"n": 0}

    def fake_is_on(_base):
        calls["n"] += 1
        ev.set()
        return True, None

    with patch.object(ld, "_q5_xos_chat_is_on", side_effect=fake_is_on):
        ok, err = ld._q5_xos_chat_wait("http://192.168.8.100:1888", False, timeout=8.0, cancel_event=ev)
    assert ok is False and "cancelled" in err and calls["n"] == 1

    seen_timeouts = []
    with patch.object(ld, "_q5_xos_chat_is_on", side_effect=lambda _b, timeout=10.0: (seen_timeouts.append(timeout), (True, None))[1]):
        ok, _ = ld._q5_xos_chat_wait("http://192.168.8.100:1888", False, timeout=0.6, request_timeout=5.0)
    assert ok is False and seen_timeouts and all(t <= 0.6 for t in seen_timeouts)

    budget = (
        ld.MicPlugin._CHAT_LOCK_TIMEOUT_S
        + 2 * ld.MicPlugin._CHAT_REQUEST_TIMEOUT_S
        + ld.MicPlugin._CHAT_POLL_TIMEOUT_S
        + ld.MicPlugin._DEVICE_PROBE_TIMEOUT_S
    )
    # _START_BUDGET_S caps total pre-Popen time below agent-core's 30s MCP timeout
    # (leaving headroom for spawn_lock, exit probe, and abort cleanup).
    assert ld.MicPlugin._START_BUDGET_S < 30.0
    assert budget - ld.MicPlugin._DEVICE_PROBE_TIMEOUT_S < ld.MicPlugin._START_BUDGET_S


def test_retry_after_stop_does_not_resurrect_or_close_xos_chat():
    mic = _make_mic()
    with _mic_env(mic) as m:
        mic.start(release_xos_chat=True, _from_retry=True)
        assert mic.dispatch("info", {})["state"] == "idle"
        m["_q5_xos_chat_is_on"].assert_not_called()
        m["_q5_xos_chat_set"].assert_not_called()
        m["Popen"].assert_not_called()


def test_pump_eof_logs_stderr_reports_error_and_schedules_retry(capsys):
    mic = _make_mic()
    proc = _FakeProc(stderr_bytes=b"RuntimeError: snd_pcm_open(plughw:2,0) failed: -16")
    with _mic_env(mic, Popen={"return_value": proc}), patch.object(mic, "_schedule_retry") as sched:
        assert mic.dispatch("start", {})["state"] == "loading"
        proc.closed.set()
        deadline = time.monotonic() + 2.0
        while mic.dispatch("info", {})["state"] != "error" and time.monotonic() < deadline:
            time.sleep(0.01)
        info = mic.dispatch("info", {})
        assert info["state"] == "error"
        assert "snd_pcm_open(plughw:2,0) failed: -16" in info["message"]
        assert "snd_pcm_open(plughw:2,0) failed: -16" in capsys.readouterr().out
        sched.assert_called_once()


def test_start_under_xos_chat_lock_does_not_deadlock():
    mic = _make_mic()
    with ld._Q5_XOS_CHAT_LOCK, _mic_env(mic):
        mic.start()
        assert _wait_running(mic)["state"] == "running"


def test_startup_exit_and_popen_oserror_report_error_and_retry():
    mic = _make_mic()
    proc = _FakeProc()
    with _mic_env(
        mic,
        _raise_if_remote_process_exited={"side_effect": RuntimeError("snd_pcm_open failed: -16")},
        Popen={"return_value": proc},
    ) as m, patch.object(mic, "_schedule_retry") as sched:
        res = mic.dispatch("start", {})
        assert res["state"] == "error" and "-16" in res["message"]
        assert m["Popen"].call_count == 1 and proc.closed.is_set()
        sched.assert_called_once()

    with _mic_env(mic, Popen={"side_effect": OSError("spawn failed")}) as m, \
         patch.object(mic, "_schedule_retry") as sched:
        res = mic.dispatch("start", {})
        assert res["state"] == "error" and "spawn failed" in res["message"]
        assert m["Popen"].call_count == 1
        sched.assert_called_once()


def test_audio_handoff_pause_resume_preserves_release_and_respects_user_stop():
    mic = _make_mic()
    with patch.object(ld, "_Q5_MIC_PLUGIN", mic), _mic_env(mic) as m:
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        ld._stop_active_mic_plugin()
        assert mic.dispatch("info", {})["state"] == "idle"
        # Resume reclaims XOS chat even if XOS reports ON after playback.
        m["_q5_xos_chat_is_on"].return_value = (True, None)
        ld._start_active_mic_plugin()
        assert _wait_running(mic)["state"] == "running"
        m["_q5_xos_chat_set"].assert_called_once()

        # Explicit user stop while paused for audio must prevent resurrection.
        ld._stop_active_mic_plugin()
        mic.stop()
        ld._start_active_mic_plugin()
        assert mic.dispatch("info", {})["state"] == "idle"


def test_retry_thread_delegates_and_survives_exceptions(capsys):
    mic = _make_mic()
    with _mic_env(mic, _q5_xos_chat_is_on={"return_value": (True, None)}), \
         patch.object(mic, "_schedule_retry"):
        mic.start()
        mic._retry_wakeup.wait = lambda _t=None: False
        calls = {"n": 0}

        def flaky_start(*, release_xos_chat=False, _from_retry=False):
            assert release_xos_chat is False and _from_retry is True
            calls["n"] += 1
            if calls["n"] == 1:
                raise RuntimeError("transient glitch")
            mic.dispatch("stop", {})

        with patch.object(mic, "start", side_effect=flaky_start):
            mic._retry_after_chat_releases()
        assert calls["n"] == 2
        assert "retry tick failed: transient glitch" in capsys.readouterr().out


def test_retry_log_dedup_and_stop_cancellation_silence(capsys):
    mic = _make_mic()
    with _mic_env(mic, _q5_xos_chat_is_on={"return_value": (True, None)}) as m, \
         patch.object(mic, "_schedule_retry"):
        mic.start()
        mic.start(_from_retry=True)
        mic.start(_from_retry=True)
        assert m["_q5_xos_chat_is_on"].call_count == 3
        assert capsys.readouterr().out.count("capture deferred while XOS chat owns the audio route") == 1

    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"return_value": (True, None)},
        _q5_xos_chat_set={"return_value": (False, "xos busy")},
    ), patch.object(mic, "_schedule_retry"):
        mic.dispatch("start", {})
        mic.start(_from_retry=True)
        mic.start(_from_retry=True)
        out = capsys.readouterr().out
        assert out.count("releasing XOS chat audio route") == 1
        assert out.count("XOS chat did not release audio route: xos busy") == 1

    entered, release = threading.Event(), threading.Event()

    def cancelled_wait(_base, _wanted, _timeout, cancel_event=None, **_kw):
        del cancel_event
        entered.set()
        release.wait(2.0)
        return False, "XOS chat wait cancelled"

    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"return_value": (True, None)},
        _q5_xos_chat_wait={"side_effect": cancelled_wait},
    ):
        t = threading.Thread(target=mic.dispatch, args=("start", {}))
        t.start()
        assert entered.wait(2.0)
        mic.stop()
        release.set()
        t.join(timeout=2.0)
    assert "did not release audio route" not in capsys.readouterr().out

    mic._log_status_once("k1", "[MicPlugin] m1")
    mic._log_status_once("k2", "[MicPlugin] m2")
    mic._log_status_once("k1", "[MicPlugin] m1")
    mic._log_status_once("k2", "[MicPlugin] m2")
    out2 = capsys.readouterr().out
    assert out2.count("[MicPlugin] m1") == 1 and out2.count("[MicPlugin] m2") == 1


def test_stop_during_startup_check_and_lock_wait_abort_cleanly():
    mic = _make_mic()
    stop_calls = []

    class _CountingProc(_FakeProc):
        def __init__(self):
            super().__init__()
            self.waited = False

        def wait(self, timeout=None):
            del timeout
            self.waited = True

    proc = _CountingProc()
    in_check, stop_started = threading.Event(), threading.Event()

    def gated_check(*_a, **_kw):
        in_check.set()
        assert stop_started.wait(2.0)
        deadline = time.monotonic() + 1.0
        while mic.dispatch("info", {})["state"] != "idle" and time.monotonic() < deadline:
            time.sleep(0.005)

    def stopper():
        assert in_check.wait(2.0)
        stop_started.set()
        mic.stop()

    t = threading.Thread(target=stopper)
    with _mic_env(
        mic,
        _stop_remote_mic_capture={"side_effect": lambda *_a, **_kw: stop_calls.append(1)},
        _raise_if_remote_process_exited={"side_effect": gated_check},
        Popen={"return_value": proc},
    ):
        t.start()
        mic.dispatch("start", {})
        t.join(timeout=2.0)
    assert proc.closed.is_set() and proc.waited is True and len(stop_calls) >= 2

    # Stop while start() is waiting on _Q5_XOS_CHAT_LOCK cancels it before any XOS/Popen call.
    real_lock = ld._Q5_XOS_CHAT_LOCK
    waiting = threading.Event()

    class _Proxy:
        def acquire(self, blocking=True, timeout=-1):
            waiting.set()
            return real_lock.acquire(blocking=blocking, timeout=timeout)

        def release(self):
            real_lock.release()

    with patch.object(ld, "_Q5_XOS_CHAT_LOCK", _Proxy()), _mic_env(mic) as m:
        real_lock.acquire()
        try:
            w = threading.Thread(target=mic.dispatch, args=("start", {}), daemon=True)
            w.start()
            assert waiting.wait(2.0)
            mic.stop()
        finally:
            real_lock.release()
        w.join(timeout=2.0)
        assert not w.is_alive()
        assert mic.dispatch("info", {})["state"] == "idle"
        m["_q5_xos_chat_is_on"].assert_not_called()
        m["_q5_xos_chat_set"].assert_not_called()
        m["Popen"].assert_not_called()


def test_alsa_script_and_pidfile_shell_helpers():
    script = ld._q5_alsa_mic_command("plughw:2,0", 16000, 1, open_retry_s=6.0)
    compile(script, "<q5_alsa_mic_command>", "exec")
    assert "rc != -16" in script and "time.sleep(0.1)" in script

    shell = ld._q5_mic_capture_shell("true")
    assert "grep -aq '^q5_mic_capture'" in shell
    assert 'test "$pid" != "$$"' in shell
    assert shell.index("kill ") < shell.index('echo $$ > "$pidfile"')


def test_device_cache_and_invalidation_on_failure():
    mic = _make_mic(device="auto")
    with _mic_env(mic, _find_remote_mic_device={"return_value": "plughw:2,0"}) as m:
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        mic.stop()
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        assert m["_find_remote_mic_device"].call_count == 1

    with _mic_env(
        mic,
        _find_remote_mic_device={"return_value": "plughw:3,0"},
        _raise_if_remote_process_exited={"side_effect": RuntimeError("boom")},
    ) as m, patch.object(mic, "_schedule_retry"):
        assert mic.dispatch("start", {})["state"] == "error"
        assert m["_find_remote_mic_device"].call_count == 0

    with _mic_env(mic, _find_remote_mic_device={"return_value": "plughw:3,0"}) as m:
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        assert m["_find_remote_mic_device"].call_count == 1


def test_xos_lock_timeout_and_release_before_probe_and_popen():
    mic = _make_mic(device="auto")
    held, release = threading.Event(), threading.Event()

    def hold():
        with ld._Q5_XOS_CHAT_LOCK:
            held.set()
            release.wait(5.0)

    holder = threading.Thread(target=hold, daemon=True)
    holder.start()
    assert held.wait(2.0)
    try:
        with patch.object(mic, "_CHAT_LOCK_TIMEOUT_S", 0.15), \
             patch.object(mic, "_schedule_retry") as sched, \
             _mic_env(mic) as m:
            res = mic.dispatch("start", {})
            assert res["state"] == "loading" and "busy" in res["message"].lower()
            sched.assert_called_once()
            m["_q5_xos_chat_is_on"].assert_not_called()
            m["Popen"].assert_not_called()
    finally:
        release.set()
        holder.join(timeout=2.0)

    def lock_free():
        out = {"free": False}

        def probe():
            got = ld._Q5_XOS_CHAT_LOCK.acquire(blocking=False)
            out["free"] = got
            if got:
                ld._Q5_XOS_CHAT_LOCK.release()

        t = threading.Thread(target=probe)
        t.start()
        t.join(timeout=2.0)
        return out["free"]

    probe_free, popen_free = [], []
    with _mic_env(
        mic,
        _find_remote_mic_device={"side_effect": lambda *_a, **_kw: (probe_free.append(lock_free()), "plughw:2,0")[1]},
        Popen={"side_effect": lambda *_a, **_kw: (popen_free.append(lock_free()), _FakeProc(first_frame=True))[1]},
    ):
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
    assert probe_free == [True] and popen_free == [True]


def test_release_latch_clears_and_explicit_start_preempts_stalled_boot():
    mic = _make_mic()
    with _mic_env(mic) as m:
        mic.start()
        assert _wait_running(mic)["state"] == "running"
        assert mic.dispatch("start", {})["state"] == "running"
        m["_q5_xos_chat_set"].assert_not_called()

    stalled, fresh = _FakeProc(first_frame=False), _FakeProc(first_frame=True)
    procs = [stalled, fresh]
    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"side_effect": [(False, None), (True, None)]},
        Popen={"side_effect": lambda *_a, **_kw: procs.pop(0)},
    ) as m:
        mic.start()
        assert mic.dispatch("info", {})["state"] == "loading"
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        assert stalled.closed.is_set()
        m["_q5_xos_chat_set"].assert_called_once()


def test_retry_skips_in_flight_start_and_concurrent_starts_serialize():
    mic = _make_mic(device="auto")
    in_probe, release_probe = threading.Event(), threading.Event()

    def slow_find(*_a, **_kw):
        in_probe.set()
        release_probe.wait(2.0)
        return "plughw:2,0"

    with _mic_env(mic, _find_remote_mic_device={"side_effect": slow_find}) as m:
        w = threading.Thread(target=mic.dispatch, args=("start", {}))
        w.start()
        assert in_probe.wait(2.0)
        mic.start(_from_retry=True)
        release_probe.set()
        w.join(timeout=2.0)
        assert m["_q5_xos_chat_is_on"].call_count == 1 and m["Popen"].call_count == 1

    mic2 = _make_mic()
    in_popen_1, release_popen_1, second_queried = threading.Event(), threading.Event(), threading.Event()
    procs, calls = [], {"popen": 0, "query": 0}

    def query(*_a, **_kw):
        calls["query"] += 1
        if calls["query"] == 2:
            second_queried.set()
        return False, None

    def gated_popen(*_a, **_kw):
        calls["popen"] += 1
        p = _FakeProc(first_frame=True)
        procs.append(p)
        if calls["popen"] == 1:
            in_popen_1.set()
            release_popen_1.wait(2.0)
        return p

    with _mic_env(mic2, _q5_xos_chat_is_on={"side_effect": query}, Popen={"side_effect": gated_popen}):
        t1 = threading.Thread(target=mic2.dispatch, args=("start", {}))
        t1.start()
        assert in_popen_1.wait(2.0)
        t2 = threading.Thread(target=mic2.dispatch, args=("start", {}))
        t2.start()
        assert second_queried.wait(2.0)
        release_popen_1.set()
        t1.join(timeout=2.0)
        t2.join(timeout=2.0)
        assert len(procs) == 2 and procs[0].closed.is_set() and not procs[1].closed.is_set()


def test_loading_to_running_transition_and_stop_hygiene(capsys):
    mic = _make_mic()
    frame_ready = threading.Event()
    proc = _FakeProc(first_frame=True, frame_ready=frame_ready)
    with _mic_env(mic, Popen={"return_value": proc}):
        res = mic.dispatch("start", {})
        assert res["state"] == "loading" and "waiting" in res["message"]
        frame_ready.set()
        info = _wait_running(mic)
        assert info["state"] == "running" and info["frames_sent"] >= 1 and "message" not in info
        out = capsys.readouterr().out
        assert "capture starting on device" in out and "capture active from device" in out

    # stop() must not hold self._lock across remote cleanup.
    in_remote, release_remote, info_done = threading.Event(), threading.Event(), threading.Event()
    info_result = {}

    def slow_remote(*_a, **_kw):
        in_remote.set()
        release_remote.wait(2.0)

    with patch.object(ld, "_stop_remote_mic_capture", side_effect=slow_remote):
        st = threading.Thread(target=mic.stop)
        st.start()
        assert in_remote.wait(2.0)
        rd = threading.Thread(target=lambda: (info_result.update(mic.dispatch("info", {})), info_done.set()))
        rd.start()
        assert info_done.wait(0.5) and info_result["state"] == "idle"
        release_remote.set()
        st.join(timeout=2.0)

    # stop() reaps a stubborn process and closes both streams.
    class _StubbornProc(_FakeProc):
        def __init__(self):
            super().__init__()
            self.wait_calls = 0
            self.killed = False

        def wait(self, timeout=None):
            del timeout
            self.wait_calls += 1
            if self.wait_calls == 1:
                raise subprocess.TimeoutExpired(cmd="ssh", timeout=0.5)

        def kill(self):
            self.killed = True
            super().kill()

    stubborn = _StubbornProc()
    with _mic_env(mic, Popen={"return_value": stubborn}):
        assert mic.dispatch("start", {})["state"] == "loading"
        mic.stop()
    assert stubborn.killed and stubborn.wait_calls == 2
    assert stubborn.stdout.stream_closed and stubborn.stderr.stream_closed


def test_stop_joins_pump_and_stale_pump_cannot_increment_new_session():
    mic = _make_mic()
    old_ready, published, allow_return = threading.Event(), threading.Event(), threading.Event()
    procs = [_FakeProc(first_frame=True, frame_ready=old_ready), _FakeProc(first_frame=False)]
    mic._client = types.SimpleNamespace(publish_audio=lambda _c: (published.set(), allow_return.wait(2.0)))
    with _mic_env(mic, Popen={"side_effect": lambda *_a, **_kw: procs.pop(0)}):
        mic.dispatch("start", {})
        old_ready.set()
        assert published.wait(2.0)
        st = threading.Thread(target=mic.stop)
        st.start()
        st.join(timeout=0.3)
        allow_return.set()
        st.join(timeout=2.0)
        res = mic.dispatch("start", {})
        time.sleep(0.05)
        assert res["state"] == "loading" and mic.dispatch("info", {})["frames_sent"] == 0


def test_non_dict_json_and_tool_description():
    class _FakeResp:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def read(self):
            return b"[]"

    with patch.object(ld.urllib.request, "urlopen", return_value=_FakeResp()):
        chat_on, err = ld._q5_xos_chat_is_on("http://192.168.8.100:1888")
    assert chat_on is None and "non-object JSON" in err

    desc = _make_mic().get_tool()["description"].lower()
    assert "xos voice chat" in desc and "project start" in desc


def test_pause_for_audio_does_not_promote_passive_boot_mic():
    mic = _make_mic()
    with _mic_env(mic, _q5_xos_chat_is_on={"return_value": (True, None)}) as m, \
         patch.object(mic, "_schedule_retry"):
        mic.start()
        assert mic.dispatch("info", {})["state"] == "loading"
        mic.pause_for_audio()
        mic.resume_after_audio()
        assert mic.dispatch("info", {})["state"] == "loading"
        m["_q5_xos_chat_set"].assert_not_called()
        m["Popen"].assert_not_called()


def test_double_pause_for_audio_preserves_resume_and_explicit_owner():
    mic = _make_mic()
    chat_state = {"on": False}
    set_calls = []
    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"side_effect": lambda *_a, **_kw: (chat_state["on"], None)},
        _q5_xos_chat_set={"side_effect": lambda _b, p, **_kw: set_calls.append(p) or (True, None)},
    ) as m, patch.object(mic, "_schedule_retry"):
        mic.dispatch("start", {})
        assert _wait_running(mic)["state"] == "running"
        mic.pause_for_audio()
        mic.pause_for_audio()
        chat_state["on"] = True
        mic.resume_after_audio()
        assert mic.dispatch("info", {})["state"] == "idle"
        assert set_calls == []
        mic.resume_after_audio()
        assert _wait_running(mic)["state"] == "running"
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        assert m["Popen"].call_count == 2


def test_stop_remote_mic_capture_logs_timeout(capsys):
    assert inspect.signature(ld._stop_remote_mic_capture).parameters["timeout"].default >= 5.0
    with patch.object(
        ld, "_q5_remote_command",
        side_effect=ld.subprocess.TimeoutExpired(cmd="ssh", timeout=5.0),
    ):
        ld._stop_remote_mic_capture()
    assert "timed out" in capsys.readouterr().out


def test_pause_for_audio_on_idle_mic_stays_idle():
    mic = _make_mic()
    with _mic_env(mic) as m:
        mic.pause_for_audio()
        mic.resume_after_audio()
        assert mic.dispatch("info", {})["state"] == "idle"
        m["Popen"].assert_not_called()


def test_audio_play_resumes_mic_after_releasing_xos_chat_lock():
    plugin = object.__new__(ld.AudioPlugin)
    plugin._xos_chat_start_for_playback = lambda: (None, "boom")
    lock_free_on_resume = []

    def fake_start_mic():
        def probe():
            acquired = ld._Q5_XOS_CHAT_LOCK.acquire(blocking=False)
            lock_free_on_resume.append(acquired)
            if acquired:
                ld._Q5_XOS_CHAT_LOCK.release()
        t = threading.Thread(target=probe)
        t.start()
        t.join(timeout=1.0)

    with patch.object(ld, "_stop_active_speaker_plugin"), \
         patch.object(ld, "_stop_active_mic_plugin"), \
         patch.object(ld, "_start_active_mic_plugin", side_effect=fake_start_mic):
        res = plugin._play({"path": "/tmp/a.wav"}, 1)
    assert res["state"] == "error"
    assert lock_free_on_resume == [True]


def test_audio_play_resumes_mic_when_play_raises():
    plugin = object.__new__(ld.AudioPlugin)
    plugin._xos_chat_start_for_playback = lambda: (_ for _ in ()).throw(RuntimeError("boom"))
    resumed = []
    with patch.object(ld, "_stop_active_speaker_plugin"), \
         patch.object(ld, "_stop_active_mic_plugin"), \
         patch.object(ld, "_start_active_mic_plugin", side_effect=lambda: resumed.append(True)):
        try:
            plugin._play({"path": "/tmp/a.wav"}, 1)
            assert False, "expected RuntimeError"
        except RuntimeError as exc:
            assert "boom" in str(exc)
    assert resumed == [True]


def test_explicit_start_on_running_boot_mic_records_explicit_owner():
    mic = _make_mic()
    chat_state = {"on": False}
    set_calls = []
    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"side_effect": lambda *_a, **_kw: (chat_state["on"], None)},
        _q5_xos_chat_set={"side_effect": lambda _b, p, **_kw: set_calls.append(p) or (True, None)},
    ) as m, patch.object(mic, "_schedule_retry"):
        mic.start()
        assert _wait_running(mic)["state"] == "running"
        assert m["Popen"].call_count == 1
        # Explicit start on active boot stream must NOT restart, yet records ownership.
        res = mic.dispatch("start", {})
        assert res["state"] == "running"
        assert m["Popen"].call_count == 1
        mic.pause_for_audio()
        chat_state["on"] = True
        mic.resume_after_audio()
        assert _wait_running(mic)["state"] == "running"
        assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
        assert m["Popen"].call_count == 2


def _wait_state(mic, state: str, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        info = mic.dispatch("info", {})
        if info["state"] == state:
            return info
        time.sleep(0.01)
    return mic.dispatch("info", {})


def _stream_ends_then_chat_rearms(explicit: bool):
    """Run a mic until its stream ends, re-arm XOS chat, then fire one retry tick."""
    mic = _make_mic()
    chat_state = {"on": False}
    set_calls = []
    procs = []

    def spawn(*_a, **_kw):
        procs.append(_FakeProc(first_frame=True))
        return procs[-1]

    with _mic_env(
        mic,
        _q5_xos_chat_is_on={"side_effect": lambda *_a, **_kw: (chat_state["on"], None)},
        _q5_xos_chat_set={"side_effect": lambda _b, p, **_kw: set_calls.append(p) or (True, None)},
        Popen={"side_effect": spawn},
    ), patch.object(mic, "_schedule_retry"):
        if explicit:
            mic.dispatch("start", {})
        else:
            mic.start()
        assert _wait_running(mic)["state"] == "running"
        procs[0].closed.set()  # remote capture exits on its own
        assert _wait_state(mic, "error")["state"] == "error"
        chat_state["on"] = True  # e.g. someone re-enabled XOS voice chat
        mic.start(_from_retry=True)
        return mic.dispatch("info", {}), set_calls, len(procs)


def test_explicit_owner_reclaims_route_after_stream_ends():
    # The canvas started this card, so it keeps owning the audio route: a
    # retry after the stream died releases XOS chat again instead of waiting
    # for it forever.
    info, set_calls, spawned = _stream_ends_then_chat_rearms(explicit=True)
    assert set_calls == ["/robot/chat/quit_chat?lang=zh"]
    assert spawned == 2
    assert info["state"] in ("loading", "running")


def test_passive_boot_mic_never_releases_chat_after_stream_ends():
    info, set_calls, spawned = _stream_ends_then_chat_rearms(explicit=False)
    assert set_calls == []
    assert spawned == 1
    assert info["state"] == "loading"
