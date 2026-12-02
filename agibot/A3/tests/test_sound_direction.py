"""agibot/A3 sound-direction tests -- no ROS, no microphone, no numpy beyond pip.

Ported from `noetix/bumi/tests/test_sound_direction.py` with the channel count
changed 8 -> 4, plus the three things that are A3-specific:

* `signed_angle` (the [0, 360) -> (-180, 180] mapping that Bumi does inline),
* `_ArecordPcm.read` looping over short reads -- the handover flagged "ALSA may
  return less than a full frame" as a risk, and `read()` on an unbuffered pipe
  returns whatever one syscall produced,
* the plugin contract (tool shape, `start` never spawning, `info` refusing to
  claim `running` without calibration).

The plugin imports `std_msgs` at construction time, so a fake package is
installed in `sys.modules` before `direction_card` is imported -- the same
stubbing strategy `agibot/A3/tests/test_device.py` uses for rclpy.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest agibot/A3/tests -q
"""

from __future__ import annotations

import json
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

DEVICE_DIR = Path(__file__).resolve().parent.parent
if str(DEVICE_DIR) not in sys.path:
    sys.path.insert(0, str(DEVICE_DIR))


class _FakeString:
    def __init__(self):
        self.data = ""


std_msgs = types.ModuleType("std_msgs")
std_msgs_msg = types.ModuleType("std_msgs.msg")
std_msgs_msg.String = _FakeString
std_msgs.msg = std_msgs_msg
sys.modules.setdefault("std_msgs", std_msgs)
sys.modules.setdefault("std_msgs.msg", std_msgs_msg)

import direction_card  # noqa: E402
from direction_card import (SoundDirectionPlugin, _RemotePcm,  # noqa: E402
                            capture_command, load_calibration)
from sound_direction import (CHANNELS, SoundActivityGate, estimate_angle,  # noqa: E402
                             estimate_signature, signed_angle)

# A well-conditioned but non-orthogonal basis, so the least-squares fit is
# actually exercised rather than short-circuited by an orthogonal projection.
FRONT = (2.0, -1.0, 0.0)
RIGHT = (0.0, 1.0, -2.0)


def frame(level, dc=100):
    """One 640-frame A3 block: all four channels carry the same tone."""
    wave = np.tile([dc + level, dc - level], 320)
    return np.stack([wave] * CHANNELS, axis=1).reshape(-1)


# ---- activity gate ----------------------------------------------------


def test_activity_gate_detects_normal_speech_with_dc_offset_and_short_pause():
    gate = SoundActivityGate()

    assert not any(gate.accepts(frame(40)) for _ in range(8))
    assert not gate.accepts(frame(85))  # 单帧升高不等于持续说话。
    assert gate.accepts(frame(85))
    assert not any(gate.accepts(frame(40)) for _ in range(6))
    assert not gate.accepts(frame(60))  # 停顿期不以较低门限刷新声源方向。
    assert not gate.accepts(frame(85))
    assert gate.accepts(frame(85))  # 下一次明显发声后继续定位。
    assert not gate.accepts(np.zeros(CHANNELS * 640 + 1, dtype=np.int16))


def test_activity_gate_does_not_extend_voice_on_modest_continuous_noise():
    gate = SoundActivityGate()

    assert not any(gate.accepts(frame(40)) for _ in range(8))
    assert not gate.accepts(frame(85))
    assert gate.accepts(frame(85))
    # 短暂发声之后，风扇声约为背景的 1.33 倍，不应持续刷新方向。
    assert not any(gate.accepts(frame(53)) for _ in range(16))
    assert not gate.accepts(frame(60))  # 保持期已经结束。


def test_activity_gate_keeps_accepting_during_sustained_speech():
    gate = SoundActivityGate()

    assert not any(gate.accepts(frame(40)) for _ in range(8))
    assert not gate.accepts(frame(85))
    assert gate.accepts(frame(85))
    # 连续说话不能把自己抬成背景；同电平发声仍要持续定位。
    accepted = [gate.accepts(frame(85)) for _ in range(50)]
    assert sum(accepted) >= 40
    assert gate.accepts(frame(85))


def test_activity_gate_rejects_oscillating_fan_noise():
    gate = SoundActivityGate()

    assert not any(gate.accepts(frame(40)) for _ in range(8))
    # 机器人风扇是安静段/轰鸣段交替的双峰噪声：轰鸣段 75 超过 1.8x40=72
    # 会长得和语音 onset 一模一样，必须整体拒掉。
    fan = [40.0, 40.0, 75.0, 75.0, 75.0] * 30
    assert not any(gate.accepts(frame(level)) for level in fan)


def test_activity_gate_burst_path_requires_four_times_background():
    gate = SoundActivityGate()

    assert not any(gate.accepts(frame(40)) for _ in range(8))
    # 单帧 140 落在 3x40=120 与 4x40=160 之间：强声旁路不应再放行它。
    assert not gate.accepts(frame(140))
    assert not gate.accepts(frame(40))  # 清掉连续发声计数。
    # 真正的强声（单帧 >=4x40=160）仍然立刻放行，无需两帧确认。
    assert gate.accepts(frame(165))


def test_activity_gate_uses_user_thresholds_without_changing_defaults():
    default = SoundActivityGate()
    strict = SoundActivityGate(onset_ratio=2.5, burst_ratio=4.0)
    for _ in range(8):
        assert not default.accepts(frame(40))
        assert not strict.accepts(frame(40))
    assert not default.accepts(frame(85))
    assert default.accepts(frame(85))
    assert not strict.accepts(frame(85))
    assert not strict.accepts(frame(85))


# ---- estimator ---------------------------------------------------------


def test_estimator_rejects_bad_inputs_and_off_basis_direction():
    assert estimate_signature(np.zeros(CHANNELS * 100, dtype=np.int16), CHANNELS, 16000) is None
    assert estimate_signature(np.zeros(CHANNELS * 2048 + 1, dtype=np.int16), CHANNELS, 16000) is None
    # The Bumi channel count is no longer accepted: the A3 array is four-channel.
    assert estimate_signature(np.zeros(8 * 2048, dtype=np.int16), 8, 16000) is None
    # 左正（REP-103）：front+right 指向右前 45°，即 -45°（=315）。
    assert estimate_angle(tuple(a + b for a, b in zip(FRONT, RIGHT)), FRONT, RIGHT) == 315
    assert estimate_angle((1, 1, 10), FRONT, RIGHT) is None
    assert estimate_angle((float("nan"), 1, 0), FRONT, RIGHT) is None
    assert estimate_angle(FRONT, (float("inf"), 0, 0), RIGHT) is None


def test_estimator_rejects_tiny_well_conditioned_calibration():
    assert estimate_angle((1, 1, 0), (1e-12, 0, 0), (0, 1e-12, 0)) is None
    assert estimate_angle((1, 1, 0), (0.5, 0, 0), (0, 0.5, 0)) == 315


def test_two_known_directions_calibrate_full_circle():
    # 左正（REP-103，与 vyaw 同号）：左 +、右 -。
    assert estimate_angle(FRONT, FRONT, RIGHT) == 0
    assert estimate_angle(RIGHT, FRONT, RIGHT) == 270      # 右侧 = -90°
    assert estimate_angle(tuple(-x for x in FRONT), FRONT, RIGHT) == 180
    assert estimate_angle(tuple(-x for x in RIGHT), FRONT, RIGHT) == 90   # 左侧 = +90°


def test_signed_angle_maps_onto_the_published_range():
    assert signed_angle(0) == 0
    assert signed_angle(90) == 90
    assert signed_angle(180) == 180
    assert signed_angle(270) == -90
    assert signed_angle(315) == -45
    # Nothing the estimator can return may fall outside (-180, 180].
    assert all(-180 < signed_angle(value) <= 180 for value in range(360))


def test_estimate_signature_uses_all_four_array_channels():
    rng = np.random.default_rng(7)
    source = rng.normal(0, 2000, 4096).astype(np.int16)
    shifts = (0, 2, -3, 1)
    channels = [np.roll(source, shift) for shift in shifts]
    audio = np.stack(channels, axis=1).reshape(-1)

    signature = estimate_signature(audio, channels=CHANNELS, sample_rate=16000)

    assert signature is not None
    assert np.allclose(signature, (2, -3, 1), atol=0.25)


def test_estimate_signature_resolves_subsample_delays():
    rng = np.random.default_rng(19)
    source = rng.normal(0, 2000, 4096)
    shifts = (0.0, 1.5, -2.25, 0.75)
    channels = [np.fft.irfft(
        np.fft.rfft(source) * np.exp(-2j * np.pi * np.fft.rfftfreq(len(source)) * shift),
        n=len(source)).astype(np.int16) for shift in shifts]

    signature = estimate_signature(np.stack(channels, axis=1).reshape(-1), CHANNELS, 16000)

    assert signature is not None
    assert np.allclose(signature, shifts[1:], atol=0.35)


def test_silence_and_unrelated_channels_do_not_report_a_direction():
    assert estimate_signature(np.zeros(CHANNELS * 2048, dtype=np.int16), CHANNELS, 16000) is None
    assert estimate_angle((1, 0, 0), (1, 0, 0), (2, 0, 0)) is None
    rng = np.random.default_rng(11)
    unrelated = rng.normal(0, 2000, (4096, CHANNELS)).astype(np.int16)
    # Four independent noise sources have no common delay peak.
    assert estimate_signature(unrelated.reshape(-1), CHANNELS, 16000) is None


# ---- remote capture ----------------------------------------------------
#
# The array is on the HDU and the driver runs on the ADU, so capture is an
# `ssh ... arecord` pipe -- the shape x-humanoid/tianyi2.0 already uses.


def test_capture_command_pulls_four_channels_from_the_hdu():
    command = capture_command("10.42.10.10", "agi", "secret")

    assert command[0] == "sshpass"
    assert command[1] == "-p"
    assert command[2] == "secret"
    assert command[3] == "ssh"
    assert command[-2] == "agi@10.42.10.10"
    remote = command[-1]
    assert "arecord" in remote
    assert "-c 4" in remote
    assert "-r 16000" in remote
    assert "-f S16_LE" in remote
    assert "-D hw:2,0" in remote
    assert remote.rstrip().endswith("-"), "PCM must go to stdout"


def test_capture_command_keeps_the_password_off_the_remote_argv():
    # sshpass passes it through its own flag; `ps` on the HDU must not show it.
    command = capture_command("10.42.10.10", "agi", "secret")
    remote = command[-1]

    assert "secret" not in remote
    assert "sshpass" not in remote


def test_capture_command_disables_host_key_prompting():
    # The container has no known_hosts, so a prompt would hang the worker.
    command = capture_command("10.42.10.10", "agi", "secret")

    assert "StrictHostKeyChecking=no" in command
    assert "UserKnownHostsFile=/dev/null" in command
    assert "-o" in command


class _ShortReadingStream:
    """Hands back at most 3 bytes per read, like an unbuffered pipe."""

    def __init__(self, payload):
        self.payload = payload
        self.offset = 0

    def read(self, size):
        if self.offset >= len(self.payload):
            return b""
        end = min(self.offset + min(size, 3), len(self.payload))
        chunk = self.payload[self.offset:end]
        self.offset = end
        return chunk


def test_remote_reader_loops_over_short_reads():
    reader = _RemotePcm("10.42.10.10", "agi", "secret", "hw:2,0")
    payload = bytes(range(256)) * (reader.frame_bytes // 256)
    reader._process = types.SimpleNamespace(stdout=_ShortReadingStream(payload))

    assert reader.read() == payload


def test_remote_reader_reports_end_of_stream():
    reader = _RemotePcm("10.42.10.10", "agi", "secret", "hw:2,0")
    short = b"\x00" * (reader.frame_bytes - 1)
    reader._process = types.SimpleNamespace(stdout=_ShortReadingStream(short))

    assert reader.read() is None


def test_remote_reader_refuses_to_start_without_the_ssh_tools(monkeypatch):
    monkeypatch.setattr(direction_card.shutil, "which", lambda _name: None)

    with pytest.raises(RuntimeError, match="unavailable in the driver image"):
        _RemotePcm("10.42.10.10", "agi", "secret", "hw:2,0").open()


# ---- plugin -----------------------------------------------------------


class _RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message.data)


class _FakeCore:
    def __init__(self):
        self.publisher = _RecordingPublisher()

    def create_publisher(self, msg_type, topic, qos):
        self.topic = topic
        return self.publisher


class _FakeRobot:
    def __init__(self):
        self.timers = []

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return object()


class _FakeNodes:
    namespace = "agibot_a3"

    def __init__(self):
        self.core = _FakeCore()
        self.robot = _FakeRobot()


@pytest.fixture
def calibrated(tmp_path, monkeypatch):
    """Point both calibration paths at a temporary, valid basis."""
    path = tmp_path / "calibration.json"
    path.write_text(json.dumps({"front": list(FRONT), "right": list(RIGHT)}))
    monkeypatch.setattr(direction_card, "CALIBRATION_PATH", path)
    monkeypatch.setattr(direction_card, "DEFAULT_CALIBRATION_PATH", tmp_path / "absent.json")
    monkeypatch.setattr(direction_card, "SETTINGS_PATH", tmp_path / "settings.json")
    return path


@pytest.fixture
def uncalibrated(tmp_path, monkeypatch):
    monkeypatch.setattr(direction_card, "CALIBRATION_PATH", tmp_path / "absent.json")
    monkeypatch.setattr(direction_card, "DEFAULT_CALIBRATION_PATH", tmp_path / "absent2.json")
    monkeypatch.setattr(direction_card, "SETTINGS_PATH", tmp_path / "settings.json")
    return tmp_path


def _plugin(password="secret"):
    config = {"device": "hw:2,0", "ssh_host": "10.42.10.10", "ssh_user": "agi"}
    if password is not None:
        config["ssh_password"] = password
    return SoundDirectionPlugin(_FakeNodes(), config)


def test_calibration_validation_accepts_the_measured_basis(calibrated):
    assert load_calibration() == {"front": list(FRONT), "right": list(RIGHT)}


def test_calibration_validation_rejects_wrong_length(tmp_path, monkeypatch, calibrated):
    calibrated.write_text(json.dumps({"front": [1.0, 2.0], "right": list(RIGHT)}))

    assert load_calibration() == {}


def test_calibration_validation_rejects_delays_beyond_the_search_window(
        tmp_path, monkeypatch, calibrated):
    calibrated.write_text(json.dumps({"front": [99.0, 0.0, 0.0], "right": list(RIGHT)}))

    assert load_calibration() == {}


def test_calibration_validation_rejects_an_ill_conditioned_basis(calibrated):
    # front and right collinear -> the least-squares fit has no unique answer.
    calibrated.write_text(json.dumps({"front": [1.0, 1.0, 1.0], "right": [2.0, 2.0, 2.0]}))

    assert load_calibration() == {}


def test_tool_declaration_matches_the_bumi_contract():
    tool = _plugin().get_tool()

    assert tool["name"] == "sound_direction"
    assert tool["type"] == "sensor"
    assert tool["multiInstance"] is False
    assert tool["topic_out"] == [
        {"topic": "/agibot_a3/sound_direction", "format": "sensor/sound-direction"}]
    assert "A3 Ultra" in tool["description"]
    assert tool["inputSchema"]["properties"]["action"]["enum"] == [
        "info", "start", "stop", "config"]
    sensitivity = tool["configSchema"]["properties"]["sensitivity"]
    assert sensitivity["default"] == "normal"
    assert [choice["const"] for choice in sensitivity["oneOf"]] == ["normal", "noisy"]


def test_start_is_a_status_reply_and_never_spawns(uncalibrated):
    plugin = _plugin()

    assert plugin._proc is None
    assert plugin.dispatch("start", {})["state"] == "unavailable"
    assert plugin._proc is None
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    assert plugin._proc is None


def test_info_reports_idle_with_the_calibrated_directions(calibrated):
    result = _plugin().dispatch("info", {})

    assert result["state"] == "idle"
    assert result["calibrated_directions"] == ["front", "right"]
    assert result["sound_direction"] == {"state": "no_event"}
    assert result["parameters"] == {"sensitivity": "normal"}


def test_info_reports_unavailable_without_calibration(uncalibrated):
    result = _plugin().dispatch("info", {})

    assert result["state"] == "unavailable"
    assert result["calibrated_directions"] == []


def test_info_reports_unavailable_without_the_hdu_password(calibrated):
    # Calibrated but unable to reach the array: say so, do not claim idle.
    result = _plugin(password=None).dispatch("info", {})

    assert result["state"] == "unavailable"
    assert "ssh_password" in result["message"]
    assert result["capture"] == {"host": "10.42.10.10", "user": "agi",
                                 "device": "hw:2,0"}


def test_start_refuses_without_the_hdu_password(calibrated):
    plugin = _plugin(password=None)

    assert plugin.dispatch("start", {})["state"] == "unavailable"
    assert plugin._proc is None


def test_tool_marks_the_hdu_password_as_sensitive():
    # Packaging can only blank what the tool declares, so an undeclared secret
    # would ship in clear text inside a shared Solution.
    properties = _plugin().get_tool()["configSchema"]["properties"]

    assert properties["ssh_password"]["format"] == "password"
    assert properties["ssh_password"]["x-sensitive"] is True


def test_config_round_trips_through_the_settings_file(calibrated, tmp_path):
    plugin = _plugin()

    assert plugin.dispatch("config", {"sensitivity": "noisy"}) == {
        "state": "configured", "parameters": {"sensitivity": "noisy"}}
    assert json.loads((tmp_path / "settings.json").read_text()) == {"sensitivity": "noisy"}


def test_config_rejects_unknown_and_misspelled_values(calibrated, tmp_path):
    plugin = _plugin()

    assert plugin.dispatch("config", {"sensitivity": "loud"})["state"] == "invalid_parameters"
    assert plugin.dispatch("config", {"onset_ratio": 3})["state"] == "invalid_parameters"
    assert not (tmp_path / "settings.json").exists()


def test_unknown_action_is_rejected():
    assert _plugin().dispatch("calibrate", {}) is None


def test_fresh_observation_carries_the_published_json_contract(calibrated):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    plugin._proc = types.SimpleNamespace(poll=lambda: None)

    plugin._on_worker_event({"angle_deg": 45.0, "window_start_us": 0,
                             "window_end_us": 0, "published_us": 1_733_123_456_789_000})

    payload = json.loads(nodes.core.publisher.messages[-1])
    assert payload == {
        "state": "fresh", "trigger": "sound_activity",
        "timestamp_ms": 1_733_123_456_789,
        "angle_deg": 45.0,
        "angle_convention": "robot_front_0_left_positive_ccw",
        "audio_window_start_us": 0,
        "audio_window_end_us": 0,
    }


def test_observation_is_ignored_once_the_worker_is_gone(calibrated):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    plugin._proc = types.SimpleNamespace(poll=lambda: 1)   # already exited
    before = len(nodes.core.publisher.messages)

    plugin._on_worker_event({"angle_deg": 10.0, "published_us": 1})

    assert len(nodes.core.publisher.messages) == before


def test_out_of_range_angles_are_dropped(calibrated):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    plugin._proc = types.SimpleNamespace(poll=lambda: None)
    before = len(nodes.core.publisher.messages)

    plugin._on_worker_event({"angle_deg": 181.0})
    plugin._on_worker_event({"angle_deg": float("nan")})
    plugin._on_worker_event({"angle_deg": "45"})

    assert len(nodes.core.publisher.messages) == before


def test_tick_degrades_a_live_reading_to_stale(calibrated, monkeypatch):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    plugin._proc = types.SimpleNamespace(poll=lambda: None)
    # Freeze the clock before the observation lands: _on_worker_event stamps
    # _last_direction_time with time.monotonic(), so installing the fake after
    # the fact would compare two different clocks.
    clock = {"now": 1000.0}
    monkeypatch.setattr(direction_card.time, "monotonic", lambda: clock["now"])
    plugin._on_worker_event({"angle_deg": 45.0, "published_us": 1})

    plugin._tick()
    assert json.loads(nodes.core.publisher.messages[-1])["state"] == "fresh"

    clock["now"] += 2.5
    plugin._tick()
    assert json.loads(nodes.core.publisher.messages[-1]) == {"state": "stale"}


def test_worker_no_event_clears_the_angle(calibrated):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    plugin._proc = types.SimpleNamespace(poll=lambda: None)

    plugin._on_worker_event({"angle_deg": 45.0, "published_us": 1})
    plugin._on_worker_event({"event": "no_event"})

    assert json.loads(nodes.core.publisher.messages[-1]) == {"state": "no_event"}
    assert plugin._last_direction is None


# ---- worker lifecycle ---------------------------------------------------
#
# The PR review flagged that stop() signalled only the Python worker, so an
# `arecord` child could survive holding hw:2,0 -- and the config-save path
# stops then immediately restarts the worker, so that orphan made the very
# next open fail and the card dropped to unavailable.  These pin both halves
# of the fix: the worker converts SIGTERM into a normal exit, and the plugin
# signals the whole process group.


class _FakeProcess:
    """Just enough of subprocess.Popen for _terminate's bookkeeping."""

    def __init__(self, ignore_term=False):
        self.pid = 4321
        self.signals = []
        self.ignore_term = ignore_term
        self.alive = True

    def poll(self):
        return None if self.alive else 0

    def wait(self, timeout=None):
        if (self.alive and self.ignore_term
                and direction_card._SIGKILL not in self.signals):
            raise subprocess.TimeoutExpired("worker", timeout)
        self.alive = False
        return 0

    def kill(self):
        self.signals.append(direction_card._SIGKILL)
        self.alive = False

    def terminate(self):
        self.signals.append(direction_card._SIGTERM)
        self.alive = False


def test_terminate_signals_the_worker_and_waits(monkeypatch):
    sent = []
    monkeypatch.setattr(direction_card, "_signal_process_tree",
                        lambda process, sig: sent.append(sig))
    process = _FakeProcess()

    direction_card._terminate(process)

    assert sent == [direction_card._SIGTERM]
    assert process.alive is False


def test_terminate_escalates_to_sigkill_when_the_worker_ignores_term(monkeypatch):
    sent = []
    monkeypatch.setattr(direction_card, "_signal_process_tree",
                        lambda process, sig: sent.append(sig))
    process = _FakeProcess(ignore_term=True)

    direction_card._terminate(process)

    assert sent == [direction_card._SIGTERM, direction_card._SIGKILL]


def test_terminate_leaves_an_already_dead_worker_alone(monkeypatch):
    sent = []
    monkeypatch.setattr(direction_card, "_signal_process_tree",
                        lambda process, sig: sent.append(sig))
    process = _FakeProcess()
    process.alive = False

    direction_card._terminate(process)

    assert sent == []


def test_stop_routes_through_terminate_and_reports_no_event(calibrated, monkeypatch):
    nodes = _FakeNodes()
    plugin = SoundDirectionPlugin(nodes, {})
    process = _FakeProcess()
    plugin._proc = process
    killed = []
    monkeypatch.setattr(direction_card, "_terminate", lambda p: killed.append(p))

    plugin.stop()

    assert killed == [process]
    assert plugin._proc is None
    assert json.loads(nodes.core.publisher.messages[-1]) == {"state": "no_event"}


def test_worker_is_put_in_its_own_process_group_on_posix():
    # The group is what lets stop() take `arecord` down with the worker.
    assert direction_card._spawn_kwargs(posix=True) == {"start_new_session": True}
    assert direction_card._spawn_kwargs(posix=False) == {}


# ---- start() handshake ------------------------------------------------
#
# The review asked for the launch handshake to be covered without hardware: the
# helper lifecycle functions were tested, the path that actually spawns the
# worker and waits for its READY line was not.


class _FakeWorker:
    """A Popen stand-in whose stdout is a fixed list of byte lines."""

    def __init__(self, lines=(), exit_code=None):
        self.stdout = iter(lines)
        self._exit_code = exit_code
        self.terminated = False
        self.killed = False

    def poll(self):
        return self._exit_code

    def wait(self, timeout=None):
        return self._exit_code or 0

    def terminate(self):
        self.terminated = True
        if self._exit_code is None:
            self._exit_code = 0

    def kill(self):
        self.killed = True
        self._exit_code = -9


def test_start_returns_true_after_the_worker_announces_ready(calibrated, monkeypatch):
    monkeypatch.setattr(direction_card.subprocess, "Popen",
                        lambda argv, **kwargs: _FakeWorker([b"__A3_DIRECTION_READY__\n"]))
    plugin = _plugin()

    assert plugin.start() is True
    assert plugin._proc is not None


def test_start_returns_false_when_the_worker_dies_before_ready(calibrated, monkeypatch):
    # The worker exits without ever printing READY: no stream, so the card must
    # not report itself as running.
    monkeypatch.setattr(direction_card.subprocess, "Popen",
                        lambda argv, **kwargs: _FakeWorker([b"boom\n"], exit_code=1))
    plugin = _plugin()

    assert plugin.start() is False
    assert plugin._proc is None


def test_start_returns_false_when_the_worker_never_announces_ready(calibrated, monkeypatch):
    # Still alive but its output ended without a READY line: the card must tear
    # the worker down rather than leave a half-started sensor behind.
    worker = _FakeWorker([])
    monkeypatch.setattr(direction_card.subprocess, "Popen", lambda argv, **kwargs: worker)
    plugin = _plugin()

    assert plugin.start() is False
    assert plugin._proc is None
    assert worker.terminated or worker.killed


def test_start_never_puts_the_password_on_the_command_line(calibrated, monkeypatch):
    # `ps` inside the container would show argv to anyone with exec rights.
    captured = {}

    def fake_popen(argv, **kwargs):
        captured["argv"] = argv
        captured["env"] = kwargs.get("env") or {}
        return _FakeWorker([b"__A3_DIRECTION_READY__\n"])

    monkeypatch.setattr(direction_card.subprocess, "Popen", fake_popen)
    plugin = _plugin(password="hunter2")
    assert plugin.start() is True

    assert "hunter2" not in " ".join(captured["argv"])
    assert captured["env"][direction_card._PASSWORD_ENV] == "hunter2"
