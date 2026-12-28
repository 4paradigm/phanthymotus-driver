import json
import subprocess
import wave

import numpy as np
import pytest

from deep_robotics.s10_pro.tools import probe_sound_direction as probe


@pytest.fixture
def alsa(tmp_path, monkeypatch):
    monkeypatch.setattr(probe, "ASOUND", tmp_path)
    sub = tmp_path / "card1" / "pcm0c" / "sub0"
    sub.mkdir(parents=True)
    (sub / "status").write_text("closed\n")
    (tmp_path / "card1" / "stream0").write_text("Capture: S16_LE, 6 channels")

    def unexpected(*args, **kwargs):
        pytest.fail(f"Unexpected command {args}")

    monkeypatch.setattr(probe.subprocess, "run", unexpected)
    return sub


def test_inventory_never_captures_or_changes_service(alsa, monkeypatch, capsys):
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, "active")

    monkeypatch.setattr(probe.subprocess, "run", run)
    assert probe.main([]) == 0
    report = json.loads(capsys.readouterr().out)
    assert calls == [["arecord", "-l"], ["systemctl", "is-active", "audio_node.service"]]
    assert report[str(alsa / "status")] == "closed"
    assert "6 channels" in report[str(alsa.parents[1] / "stream0")]


@pytest.mark.parametrize("device", ["plughw:1,0", "hw:3,0", "hw:1,0"])
def test_failed_idle_check_or_virtual_pcm_never_starts_recording(alsa, device, tmp_path):
    busy = alsa.with_name("sub1")
    busy.mkdir()
    (busy / "status").write_text("state: RUNNING")
    path = tmp_path / "busy.wav"
    with pytest.raises(ValueError):
        probe.record(path, device, 6, 1)
    assert not path.exists()


def test_explicit_raw_capture_and_offline_delay_report(alsa, tmp_path, monkeypatch, capsys):
    signal = np.random.default_rng(2).integers(-1000, 1000, probe.RATE)
    zero = np.zeros_like(signal)
    samples = np.column_stack([signal, np.roll(signal, 3), np.roll(signal, -4),
                               signal, zero, zero]).astype("<i2")
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, samples.tobytes(), b"")

    monkeypatch.setattr(probe.subprocess, "run", run)
    path = tmp_path / "front.wav"
    assert probe.main(["--record", str(path), "--device", "hw:1,0",
                       "--channels", "6", "--seconds", "1"]) == 0
    assert json.loads(capsys.readouterr().out)["channels"] == 6
    with pytest.raises(FileExistsError):
        probe.record(path, "hw:1,0", 6, 1)
    assert probe.main(["--analyze", str(path)]) == 0
    assert calls == [["arecord", "--nonblock", "--fatal-errors", "-D", "hw:1,0", "-t", "raw",
                      "-f", "S16_LE", "-r", "16000", "-c", "6", "-d", "1"]]
    report = json.loads(capsys.readouterr().out)
    assert report["channels"][4]["quiet"]
    pairs = {tuple(row["pair"]): row for row in report["pairs"]}
    assert len(pairs) == 15
    assert pairs[1, 2]["median_lag_samples"] == 3
    assert pairs[1, 3]["median_lag_samples"] == -4
    assert pairs[1, 2]["lag_std_samples"] == 0
    assert pairs[1, 4]["possible_copy"]
    assert pairs[1, 4]["median_lag_samples"] is None
    assert pairs[1, 5]["strong_windows"] == 0
    assert pairs[5, 6]["correlation"] is None


def _analyze_pair(tmp_path, first, second):
    path = tmp_path / "pair.wav"
    with wave.open(str(path), "wb") as wav:
        wav.setparams((2, 2, probe.RATE, 0, "NONE", ""))
        wav.writeframes(np.column_stack([first, second]).astype("<i2").tobytes())
    return probe.analyze(path)["pairs"][0]


@pytest.mark.parametrize("freq", [235, 1000, 6500])
def test_single_tone_has_no_usable_delay(tmp_path, freq):
    t = np.arange(probe.RATE) / probe.RATE
    tone = 10000 * np.sin(2 * np.pi * freq * t)
    pair = _analyze_pair(tmp_path, tone, np.roll(tone, 3))
    assert pair["active_windows"] > 0
    assert pair["strong_windows"] == 0
    assert pair["median_lag_samples"] is None


@pytest.mark.parametrize("lag", [-4, 3])
def test_inverted_broadband_preserves_delay_sign(tmp_path, lag):
    signal = np.random.default_rng(3).integers(-1000, 1000, probe.RATE)
    fan = 9000 * np.sin(2 * np.pi * 235 * np.arange(probe.RATE) / probe.RATE)
    pair = _analyze_pair(tmp_path, signal + fan, -np.roll(signal, lag) - fan)
    assert pair["correlation"] < -0.9
    assert pair["negative_peak_windows"] == pair["strong_windows"] == pair["active_windows"]
    assert pair["median_lag_samples"] == pytest.approx(lag, abs=0.02)


def test_competing_echoes_have_no_unique_delay(tmp_path):
    signal = np.random.default_rng(4).integers(-1000, 1000, probe.RATE)
    pair = _analyze_pair(tmp_path, signal, np.roll(signal, 7) - np.roll(signal, -7))
    assert pair["active_windows"] > 0
    assert pair["strong_windows"] == 0


def test_bad_capture_size_leaves_no_file(alsa, tmp_path, monkeypatch):
    def run(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 0, b"short", b"")

    monkeypatch.setattr(probe.subprocess, "run", run)
    path = tmp_path / "short.wav"
    with pytest.raises(ValueError, match="capture size"):
        probe.record(path, "hw:1,0", 6, 1)
    assert not path.exists()


def test_reject_wrong_rate(tmp_path):
    path = tmp_path / "wrong.wav"
    with wave.open(str(path), "wb") as wav:
        wav.setparams((6, 2, 48000, 0, "NONE", ""))
        wav.writeframes(bytes(6 * 2 * probe.WINDOW))
    with pytest.raises(ValueError, match="16 kHz"):
        probe.analyze(path)
