"""Offline tests for Q5 MicPlugin XOS chat route release."""

from __future__ import annotations

import importlib.util
import sys
import threading
import types
from pathlib import Path
from unittest.mock import patch

import pytest

BUNDLE = Path(__file__).resolve().parents[1] / "robotera" / "q5_bundle"


def _load_legacy_device():
    name = "q5_legacy_device_mic_test"
    if name in sys.modules:
        return sys.modules[name]

    # Provide lightweight stubs for ROS2/vendor/stdlib modules unavailable on host.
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

    stubs = {
        "audioop": sys.modules.get("audioop") or types.ModuleType("audioop"),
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
    def read(self, _n):
        return b""


class _FakeProc:
    def poll(self):
        return None

    @property
    def stdout(self):
        return _FakeStdout()

    @property
    def stderr(self):
        return _FakeStdout()

    def terminate(self):
        pass

    def wait(self, timeout=None):
        del timeout

    def kill(self):
        pass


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

    def slow_wait(_base, _wanted, _timeout):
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
            # stop() must acquire self._lock cleanly even while start() waits on XOS
            mic.stop()
            proceed_wait.set()
            t.join(timeout=2.0)
            assert not t.is_alive()
            popen.assert_not_called()
            assert mic._running is False
    finally:
        proceed_wait.set()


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


def test_alsa_busy_transient_retries_then_succeeds():
    mic = _make_mic(chat_route_settle_s=0.0)
    attempts = {"n": 0}

    def fake_check(_proc, _label):
        attempts["n"] += 1
        if attempts["n"] == 1:
            raise RuntimeError("snd_pcm_open failed: -16")

    try:
        with patch.object(ld, "_q5_xos_chat_is_on", return_value=(False, None)), \
             patch.object(ld, "_stop_remote_mic_capture"), \
             patch.object(ld, "_raise_if_remote_process_exited", side_effect=fake_check), \
             patch.object(ld.subprocess, "Popen", return_value=_FakeProc()) as popen:
            # Make backoff instant
            mic._retry_wakeup.wait = lambda _t=None: False
            res = mic.dispatch("start", {})
        assert res["state"] == "running"
        assert popen.call_count == 2
    finally:
        with patch.object(ld, "_stop_remote_mic_capture"):
            mic.stop()


def test_retry_thread_reattempts_explicit_xos_release():
    mic = _make_mic(chat_route_settle_s=0.0)
    mic._wanted = True
    mic._release_xos_chat = True
    calls = []

    def fake_start(*, release_xos_chat=False):
        calls.append(release_xos_chat)
        mic._running = True

    mic._retry_wakeup.wait = lambda _t=None: False
    with patch.object(mic, "start", side_effect=fake_start):
        mic._retry_after_chat_releases()
    assert calls == [True]
