"""Offline S10 array tests. All waveforms, delays and clocks here are synthetic."""

import importlib
import json
import math
import sys
import threading
import time
import wave
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from deep_robotics.s10_pro import sound_direction as doa
from deep_robotics.s10_pro.direction_card import STALE_S, S10SoundDirectionPlugin
from deep_robotics.s10_pro.tools.calibrate_sound_direction import AXES, calibrate

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/s10_pro"
DEVICE = "hw:CARD=TestArray,DEV=0"
CAL = {"device": DEVICE, "channels": 6, "sample_rate": 16000, "mic_channels": [1, 2, 3, 4],
       "front": [4, 0, 4], "right": [0, 4, 4]}
EPOCH = 1_800_000_000_000_000
QUIET = bytes(6 * 2 * doa.FRAME)


def synthetic(angle, blocks=12, seed=11):
    """Simulate fractional acoustic delays and independent ADC noise."""
    rng = np.random.default_rng(seed)
    n = blocks * doa.WINDOW
    spectrum = np.fft.rfft(rng.normal(0, 1400, n))
    freq = np.fft.rfftfreq(n)
    spectrum[(freq < 0.025) | (freq > 0.27)] = 0
    unit = np.array([math.cos(math.radians(angle)), -math.sin(math.radians(angle))])
    delays = np.column_stack((CAL["front"], CAL["right"])) @ unit
    pcm = rng.normal(0, 12, (n, 6))
    for ch, delay in enumerate([0, *delays]):
        pcm[:, ch] += np.fft.irfft(spectrum * np.exp(-2j * np.pi * freq * delay))
    # The two unused channels must not influence the estimator.
    pcm[:, 4] *= 500
    pcm[:, 5] = 0
    return pcm.astype("<i2")


def stream(estimator, pcm, epoch=EPOCH):
    events = []
    for i, frame in enumerate(pcm.reshape(-1, doa.FRAME, 6)):
        first = epoch + i * doa.FRAME_US
        observation = estimator.push(frame.tobytes(), first, first + doa.FRAME_US)
        if observation:
            events.append(observation)
    return events


def recording(angle):
    return np.vstack((np.zeros((8 * doa.WINDOW, 6), dtype="<i2"), synthetic(angle)))


@pytest.mark.parametrize("angle", [0, 45, 90, 135, 179, 180, -179, -135, -90, -45])
def test_directions_and_silence(angle):
    estimator = doa.Estimator(CAL, DEVICE, 6)
    audio = recording(angle)
    events = stream(estimator, audio)
    valid = [event for event in events if event["state"] == "fresh"]
    assert len(valid) >= 8
    assert all(event["state"] == "no_event" for event in events[:8])
    for event in valid:
        assert -180 < event["angle_deg"] <= 180
        assert abs((event["angle_deg"] - angle + 180) % 360 - 180) < 6
        assert event["angle_convention"] == "robot_front_0_left_positive_ccw"
        assert event["trigger"] == "sound_activity"
        assert event["audio_window_end_us"] - event["audio_window_start_us"] == 128000
        assert event["timestamp_ms"] == event["audio_window_end_us"] // 1000
    start = EPOCH + len(audio) * 1_000_000 // doa.RATE
    assert stream(estimator, np.zeros((doa.WINDOW, 6), dtype="<i2"), start) == [{"state": "no_event"}]


@pytest.mark.parametrize("change", [
    {"device": "hw:Wrong,0"}, {"channels": 4}, {"sample_rate": 48000},
    {"mic_channels": [1, 2, 3, 3]}, {"mic_channels": [1, 2, 3, 7]},
    {"mic_channels": [True, 2, 3, 4]}, {"front": [0, 0, 0]},
    {"front": [1, 2, float("nan")]}, {"right": [4, 0, 4]},
    {"right": [0, 4, 0]}, {"right": [0, 4, 50]}, {"front": None},
])
def test_reject_wrong_layout_or_unobservable_basis(change):
    with pytest.raises(ValueError):
        doa.Estimator({**CAL, **change}, DEVICE, 6)


def test_gate_rejects_fan_noise_copies_unrelated_and_dead_channels():
    n = 20 * doa.WINDOW
    rng = np.random.default_rng(36)
    tone = np.sin(2 * np.pi * 235 * np.arange(n) / doa.RATE) * 4000
    audio = synthetic(40, blocks=20)
    broken = audio.copy()
    broken[:, 1] = 0
    for bad in (np.column_stack([np.roll(tone, x) for x in [0, 4, 0, 4, 2, 3]]),
                rng.normal(0, 2000, (n, 6)), np.tile(audio[:, :1], (1, 6)), broken,
                np.full((n, 6), 1200)):
        estimator = doa.Estimator(CAL, DEVICE, 6, noisy=True)
        data = np.vstack((np.zeros((8 * doa.WINDOW, 6)), bad)).astype("<i2")
        assert all(event["state"] == "no_event" for event in stream(estimator, data))
    assert doa.estimate_signature(np.full((1024, 4), np.nan)) is None
    _, basis = doa.validate_calibration(CAL, DEVICE, 6)
    assert doa.estimate_angle(np.array([4, 0, -4]), basis) is None
    assert doa.estimate_angle(np.array([16, 0, 16]), basis) is None


def test_invalid_frames_and_gap_reset_consensus():
    estimator = doa.Estimator(CAL, DEVICE, 6)
    for data, stamp in ((QUIET[:-2], EPOCH), (QUIET, 0), (QUIET, EPOCH - 400000),
                        (QUIET, EPOCH + 400000), (QUIET, None)):
        event = estimator.push(data, stamp, EPOCH)
        assert event["state"] == "unavailable" and "angle_deg" not in event
    assert stream(estimator, recording(0))[-1]["state"] == "fresh"
    assert stream(estimator, synthetic(90, 2), EPOCH + 3_000_000) == [
        {"state": "stale"}, {"state": "no_event"}, {"state": "no_event"}]


def test_fan_below_passband_does_not_mask_a_louder_voice_band():
    pcm = recording(90).astype(float)
    pcm[:, :4] += 4000 * np.sin(2 * np.pi * 235 * np.arange(len(pcm)) / doa.RATE)[:, None]
    events = stream(doa.Estimator(CAL, DEVICE, 6, noisy=True), pcm.astype("<i2"))
    assert all(event["state"] == "no_event" for event in events[:8])
    assert sum(abs(event.get("angle_deg", 0) - 90) < 5 for event in events) >= 8


def test_triangle_detects_broadband_rise_under_loud_in_band_tone():
    cfg = {**CAL, "mic_channels": [1, 2, 3], "front": [-2, 1], "right": [1, 3]}
    rng = np.random.default_rng(123)
    n = 60 * doa.WINDOW
    pcm = rng.normal(0, 180, (n, 6))
    tone = 2200 * np.sin(2 * np.pi * 425 * np.arange(n) / doa.RATE)
    pcm[:, :3] += tone[:, None] * [1, -1, .9]
    sound = rng.normal(0, 950, n)
    sound[:20 * doa.WINDOW] = sound[36 * doa.WINDOW:] = 0
    pcm[:, :3] += np.column_stack([sound, np.roll(sound, -2), np.roll(sound, 1)])
    pcm = pcm.astype("<i2")
    events = stream(doa.Estimator(cfg, DEVICE, 6), pcm)
    assert all(e["state"] == "no_event" for e in events[:20] + events[36:])
    angles = [e["angle_deg"] for e in events if e["state"] == "fresh"]
    assert len(angles) >= 10 and max(map(abs, angles)) < 5
    strict = stream(doa.Estimator(cfg, DEVICE, 6, noisy=True), pcm)
    assert all(e["state"] == "no_event" for e in strict)


def test_triangle_rejects_single_band_rise_and_relearns_continuous_background():
    n = 80 * doa.WINDOW
    rng = np.random.default_rng(259)
    background = rng.normal(0, 300, (n, 3))
    ramp = np.sin(2 * np.pi * 1600 * np.arange(n) / doa.RATE)
    ramp[:20 * doa.WINDOW] = 0
    gate = doa.ActivityGate()
    for b in np.split(background + 300 * ramp[:, None], 80):
        assert not gate.accepts(b)
    gate = doa.ActivityGate()
    background[20 * doa.WINDOW:] *= 4
    active = [gate.accepts(b) for b in np.split(background, 80)]
    assert any(active[20:30]) and not any(active[-10:])


def test_calibrate_with_polarity_check_and_remapped_channels(tmp_path):
    paths = {}
    for axis, angle in AXES.items():
        paths[axis] = tmp_path / (axis + ".wav")
        with wave.open(str(paths[axis]), "wb") as out:
            out.setparams((6, 2, 16000, 0, "NONE", ""))
            out.writeframes(recording(angle)[:, [1, 2, 3, 0, 4, 5]].tobytes())
    data = calibrate(paths, DEVICE, [4, 1, 2, 3])
    np.testing.assert_allclose(data["front"], CAL["front"], atol=0.1)
    np.testing.assert_allclose(data["right"], CAL["right"], atol=0.1)
    with pytest.raises(ValueError, match="back"):
        calibrate({**paths, "back": paths["front"]}, DEVICE, [4, 1, 2, 3])
    with pytest.raises(ValueError, match="insufficient"):
        calibrate(paths, DEVICE, [1, 2, 3, 6])


def triangle(angle, seed=11):
    """Simulate three mics, one inverted, a copy of CH3 and two quiet tracks."""
    pcm = np.vstack((np.zeros((8 * doa.WINDOW, 6), dtype="<i2"), synthetic(angle, seed=seed)))
    pcm[:, 1] *= -1
    pcm[:, 3] = pcm[:, 2]
    pcm[:, 4:] = 1
    return pcm


def test_three_verified_mics_in_six_channel_stream(tmp_path):
    paths = {}
    for axis, angle in AXES.items():
        paths[axis] = tmp_path / (axis + ".wav")
        with wave.open(str(paths[axis]), "wb") as out:
            out.setparams((6, 2, 16000, 0, "NONE", ""))
            out.writeframes(triangle(angle).tobytes())
    with pytest.raises(ValueError, match="insufficient"):
        calibrate(paths, DEVICE, [1, 2, 3, 4])
    with pytest.raises(ValueError, match="insufficient"):
        calibrate(paths, DEVICE, [1, 3, 4])
    data = calibrate(paths, DEVICE, [1, 2, 3])
    np.testing.assert_allclose(data["front"], [4, 0], atol=0.1)
    np.testing.assert_allclose(data["right"], [0, 4], atol=0.1)
    for angle in (0, 45, 90, 135, 180, -135, -90, -45):
        events = stream(doa.Estimator(data, DEVICE, 6), triangle(angle, seed=42))
        angles = [event["angle_deg"] for event in events if event["state"] == "fresh"]
        assert len(angles) >= 8
        assert all(abs((a - angle + 180) % 360 - 180) < 6 for a in angles)


def test_triangle_requires_two_resolvable_axes_and_matching_delays():
    cfg = {**CAL, "mic_channels": [1, 2, 3], "front": [2, 4], "right": [1, 2]}
    for change in ({}, {"right": [1.3, 2]}, {"front": [4, 0, 4]}, {"mic_channels": [1, 2]}):
        with pytest.raises(ValueError):
            doa.Estimator({**cfg, **change}, DEVICE, 6)


def test_weak_third_channel_uses_two_independent_groups(tmp_path):
    rng = np.random.default_rng(261)
    n = 42 * doa.WINDOW
    wavelet = rng.normal(size=n)
    x = np.column_stack([wavelet * 1700, np.roll(wavelet, 2) * 1450, wavelet * 360])
    x += rng.normal(0, 1500, x.shape)
    samples = np.zeros((n + 14 * doa.WINDOW, 6), dtype="<i2")
    samples[12 * doa.WINDOW:-2 * doa.WINDOW, :3] = x
    cfg = {**CAL, "mic_channels": [1, 2, 3], "front": [-2, 0], "right": [-1, -2]}
    events = stream(doa.Estimator(cfg, DEVICE, 6), samples)
    long = [e for e in events if e["state"] == "fresh" and
            e["audio_window_end_us"] - e["audio_window_start_us"] == 384000]
    assert len(long) >= 3
    assert all(abs(e["angle_deg"]) > 155 for e in long)
    assert events[-1] == {"state": "no_event"}
    assert doa.pool_signatures(samples[:3 * doa.WINDOW, :3]) is None
    from deep_robotics.s10_pro.tools.calibrate_sound_direction import signatures
    path = tmp_path / "weak.wav"
    with wave.open(str(path), "wb") as wav:
        wav.setparams((6, 2, 16000, 0, "NONE", ""))
        wav.writeframes(samples.tobytes())
    _, delays = signatures(path, [1, 2, 3])
    np.testing.assert_allclose(np.median(delays, axis=0), [2., 0.], atol=.35)


@pytest.mark.parametrize("peaks", [((2, 1), (4, 1), (-1, 1)), ((2, -1), (4, 1), (2, 1))])
def test_triangle_rejects_inconsistent_delay_or_sign(monkeypatch, peaks):
    curves = np.zeros((2 * doa.WINDOW, 3))
    for pair, (lag, sign) in enumerate(peaks):
        curves[lag, pair] = sign * 0.5
    samples = synthetic(45)[:doa.WINDOW, :3]
    monkeypatch.setattr(np.fft, "irfft", lambda *_a, **_kw: curves)
    assert doa.estimate_signature(samples) is None


def test_gain_adjusted_copies_and_single_tone_cannot_establish_direction():
    x = np.random.default_rng(18).integers(-2000, 2000, doa.WINDOW)
    delayed = np.roll(x, 4)
    copies = np.column_stack((x, delayed, 2 * x + 20, -2 * delayed))
    tone = np.sin(2 * np.pi * 1000 * np.arange(doa.WINDOW) / doa.RATE) * 6000
    for count in (3, 4):
        assert doa.estimate_signature(copies[:, :count]) is None
        assert doa.estimate_signature(np.column_stack([np.roll(tone, n) for n in range(count)])) is None


@pytest.fixture
def audio(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    for key in ("S10_AUDIO_CAPTURE_DEVICE", "S10_AUDIO_CAPTURE_CHANNELS",
                "S10_AUDIO_CAPTURE_CHANNEL", "S10_AUDIO_MODE"):
        monkeypatch.delenv(key, raising=False)

    class AudioChunk:
        def __init__(self):
            self.header = SimpleNamespace(stamp=SimpleNamespace())

    monkeypatch.setitem(sys.modules, "audio_msgs.msg", SimpleNamespace(AudioChunk=AudioChunk))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    return importlib.import_module("deep_robotics.s10_pro.audio")


class Bridge:
    def __init__(self):
        self.messages = []
        self.audio = []
        self.fresh = threading.Event()

    def create_publisher(self, lane, topic, msg_type, **kwargs):
        if lane == "mic_audio":
            return SimpleNamespace(publish=self.audio.append)
        assert (lane, topic) == ("sound_direction", "/test/sound_direction")

        def publish(msg):
            self.messages.append(json.loads(msg.data))
            if self.messages[-1]["state"] == "fresh":
                self.fresh.set()
        return SimpleNamespace(publish=publish)


def test_legacy_or_unconfigured_array_never_publishes_angle(audio, tmp_path):
    nodes = SimpleNamespace(bridge=Bridge())
    for channels, reason in [(2, "native_array_required"), (6, "uncalibrated")]:
        cfg = {"audio": {"capture_device": DEVICE, "capture_channels": channels},
               "sound_direction": {"calibration_path": str(tmp_path / "missing.json")}}
        mic = audio.S10MicPlugin(cfg, "test", nodes)
        card = S10SoundDirectionPlugin(cfg, "test", mic)
        try:
            assert card.dispatch("start", {})["state"] == "unavailable"
            assert card.dispatch("info", {})["sound_direction"] == {"state": "unavailable", "reason": reason}
            assert card.dispatch("unknown", {}) is None
        finally:
            card.stop()
    assert all("angle_deg" not in m for m in nodes.bridge.messages)


def test_array_command_and_configuration(audio):
    cmd, _ = audio._audio_launch("arecord", DEVICE, "ssh", "example", "test", "", 6)
    assert "arecord" in cmd[-1] and "-c 6" in cmd[-1] and "amixer" not in cmd[-1]
    for device, index in (("plughw:1,0", 0), (DEVICE, 6), (DEVICE, -1)):
        mic = audio.S10MicPlugin({"audio": {"capture_device": device, "capture_channels": 6,
                                            "capture_channel": index}}, "", None)
        assert mic.layout_error and mic.dispatch("start", {})["state"] == "error"


def test_shared_capture_and_watchdog(audio, tmp_path, monkeypatch):
    path = tmp_path / "array.json"
    path.write_text(json.dumps(CAL))
    cfg = {"audio": {"capture_device": DEVICE, "capture_channels": 6, "capture_channel": 2},
           "sound_direction": {"calibration_path": str(path)}}
    bridge = Bridge()
    mic = audio.S10MicPlugin(cfg, "test", SimpleNamespace(bridge=bridge))
    card = S10SoundDirectionPlugin(cfg, "test", mic)
    # Eight background blocks then two agreeing blocks. The last block is
    # the first fresh result. Do not simulate a 32 ms ADC with OS sleep.
    pcm = recording(-90)[:10 * doa.WINDOW]
    calls = []
    release = threading.Event()
    taken = threading.Event()
    real_get = mic.array_frames.get

    def receive(**kwargs):
        frame = real_get(**kwargs)
        taken.set()
        return frame

    monkeypatch.setattr(mic.array_frames, "get", receive)

    class Pipe:
        count = 0

        def read(self, size):
            if self.count == len(pcm) // doa.FRAME:
                release.wait(timeout=5)
                return b""
            if self.count and not taken.wait(timeout=4):
                raise OSError("direction worker did not consume the previous frame")
            taken.clear()
            start = self.count * doa.FRAME
            self.count += 1
            return pcm[start:start + doa.FRAME].tobytes()

        def close(self):
            pass

    pipe = Pipe()
    clock = SimpleNamespace(time_ns=lambda: (EPOCH + pipe.count * doa.FRAME_US) * 1000,
                            monotonic=time.monotonic, sleep=time.sleep)
    monkeypatch.setattr(audio, "time", clock)
    monkeypatch.setattr(sys.modules[S10SoundDirectionPlugin.__module__], "time", clock)

    def popen(cmd, **kwargs):
        calls.append(cmd)
        return SimpleNamespace(stdout=pipe, stderr=None, poll=lambda: None,
                               terminate=release.set, wait=lambda timeout: None)

    monkeypatch.setattr(audio.subprocess, "Popen", popen)
    monkeypatch.setattr(audio.shutil, "which", lambda _: "arecord")
    mic.mode = "local"
    try:
        mic.start()
        card.start()
        card.start()
        assert bridge.fresh.wait(timeout=4), bridge.messages
        assert len(calls) == 1 and calls[0][0] == "arecord"
        assert bridge.audio[0].format == "audio/pcm-16k"
        for i, msg in enumerate(bridge.audio):
            assert msg.data == pcm[i * 512:(i + 1) * 512, 2].tobytes()
        event = next(m for m in bridge.messages if m["state"] == "fresh")
        stamps = [a.header.stamp.sec * 10**6 + a.header.stamp.nanosec // 1000 for a in bridge.audio]
        assert stamps == [EPOCH + i * doa.FRAME_US for i in range(20)]
        assert event["audio_window_start_us"] in stamps
        assert event["audio_window_end_us"] - doa.FRAME_US in stamps
        assert abs(event["angle_deg"] + 90) < 3
        assert card.get_tool()["topic_out"] == [
            {"topic": "/test/sound_direction", "format": "sensor/sound-direction"}]
        with card._lock:
            card._last_frame = time.monotonic() - STALE_S
            assert card.dispatch("info", {})["sound_direction"] == {"state": "stale"}
        assert card.dispatch("stop", {}) == {"state": "idle"}
        assert mic.capture_session is not None and not release.is_set()
        card.start()
        assert "angle_deg" not in card.dispatch("info", {})["sound_direction"]
        mic.stop()
        assert card.dispatch("info", {})["sound_direction"]["reason"] == "mic_unavailable"
    finally:
        card.stop()
        mic.stop()


def test_queue_full_does_not_block_mono_or_merge_partial_frames(audio):
    mic = audio.S10MicPlugin({"audio": {"capture_device": DEVICE, "capture_channels": 6}},
                             "", None)
    pcm = synthetic(45, blocks=5)
    chunks = iter([pcm.tobytes()[i:i+723] for i in range(0, pcm.nbytes, 723)] + [b""])
    mic._process = SimpleNamespace(stdout=SimpleNamespace(read=lambda n: next(chunks)),
                                   stderr=SimpleNamespace(read=lambda n: b"error"),
                                   poll=lambda: 1, returncode=1)
    messages = []
    mic._publisher = SimpleNamespace(publish=messages.append)
    session = mic.capture_session = object()
    mic._capture_loop(session=session)
    assert mic.capture_session is None and mic._last_error == "error"
    assert b"".join(m.data for m in messages) == pcm[:, 0].tobytes()
    assert mic.array_frames.full()
    assert mic.array_frames.get_nowait()[2] == pcm[:512].tobytes()


def test_marketplace_and_image_contain_card():
    manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
    assert {"name": "sound_direction", "type": "sensor"} in manifest["cards"]
    image = (DRIVER / "Dockerfile").read_text()
    assert all(name in image for name in ("sound_direction.py", "direction_card.py",
                                          "sound_direction_sectors.py"))
    settings = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    assert settings["audio"]["capture_channels"] == 2
    assert settings["sound_direction"]["calibration_path"].endswith("sound_direction_calibration.json")
