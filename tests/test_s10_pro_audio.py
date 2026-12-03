from __future__ import annotations

import importlib.util
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "s10_pro"


def _load_audio(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location("s10_pro_audio_for_test", DRIVER / "audio.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_audio_cards_advertise_asr_and_tts_contracts(monkeypatch):
    audio = _load_audio(monkeypatch)
    mic = audio.S10MicPlugin({"audio": {}}, "s10_pro", nodes=None)
    speaker = audio.S10SpeakerPlugin({"audio": {}, "ros": {"core_domain_id": None}})

    mic_tool = mic.get_tool()
    speaker_tool = speaker.get_tool()
    assert mic_tool["name"] == "mic"
    assert mic_tool["topic_out"] == [{
        "topic": "/s10_pro/mic/audio",
        "format": "audio/pcm-16k",
        "message_type": "audio_msgs/msg/AudioChunk",
    }]
    assert speaker_tool["topic_in"] == [{
        "format": "audio/pcm-16k",
        "message_type": "audio_msgs/msg/AudioChunk",
    }]
    assert speaker_tool["inputSchema"]["x-resource"] == "mouth"
    assert mic.dispatch("start", {})["state"] == "error"
    assert speaker.dispatch("start", {})["error"] == "input_topic is required"
    assert mic.dispatch("unknown", {}) is None
    assert speaker.dispatch("unknown", {}) is None


def test_audio_device_names_and_pcm_commands(monkeypatch):
    audio = _load_audio(monkeypatch)
    assert audio._pcm_card("default") == "default"
    assert audio._pcm_card("1,0") == "plughw:1,0"
    assert audio._pcm_card("hw:1,0") == "hw:1,0"
    assert audio._capture_command("plughw:CARD=Speaker,DEV=0") == [
        "arecord", "-q", "-D", "plughw:CARD=Speaker,DEV=0", "-t", "raw", "-f", "S16_LE",
        "-r", "16000", "-c", "6",
    ]
    assert audio._capture_command("default", channels=1) == [
        "arecord", "-q", "-D", "default", "-t", "raw", "-f", "S16_LE",
        "-r", "16000", "-c", "1",
    ]
    interleaved = [
        sample
        for _ in range(512)
        for sample in (-35, 200, 100, 100, 1, 2)
    ]
    assert audio._extract_mono_pcm(audio.struct.pack("<3072h", *interleaved)) == audio.struct.pack(
        "<512h", *([-35] * 512))
    mono_payload = audio.struct.pack("<512h", *([42] * 512))
    assert audio._extract_mono_pcm(mono_payload, channels=1, channel=0) == mono_payload

    capture_setup = audio._capture_launch_command("plughw:CARD=Speaker,DEV=0")
    assert capture_setup[:2] == ["sh", "-lc"]
    assert "amixer -c Speaker cset name='Mic Capture Switch' on" in capture_setup[2]
    assert "amixer -c 0" not in capture_setup[2]
    assert "arecord -q -D plughw:CARD=Speaker,DEV=0" in capture_setup[2]
    assert "-c 6" in capture_setup[2]

    custom_setup = audio._capture_launch_command("plughw:CARD=USB,DEV=0", channels=1)
    assert custom_setup == [
        "arecord", "-q", "-D", "plughw:CARD=USB,DEV=0", "-t", "raw", "-f", "S16_LE",
        "-r", "16000", "-c", "1",
    ]

    playback_setup = audio._playback_launch_command("plughw:CARD=rockchipes8388,DEV=0")
    assert playback_setup[:2] == ["sh", "-lc"]
    assert "amixer -c rockchipes8388 cset name='Speaker Switch' on" in playback_setup[2]
    assert "aplay -q -D plughw:CARD=rockchipes8388,DEV=0" in playback_setup[2]
    assert audio._playback_launch_command("default")[0:4] == ["aplay", "-q", "-D", "default"]

    busy_hint = audio._format_capture_error(
        "plughw:CARD=Speaker,DEV=0",
        "arecord: main:834: audio open error: Device or resource busy\n",
        1,
    )
    assert "Device or resource busy" in busy_hint
    assert "audio_node.service" in busy_hint
    assert "nodectl_CD1.yaml" in busy_hint
    assert audio._playback_command("default")[0:4] == ["aplay", "-q", "-D", "default"]


def test_capture_channel_layout_defaults_and_overrides(monkeypatch):
    audio = _load_audio(monkeypatch)
    monkeypatch.delenv("S10_AUDIO_CAPTURE_CHANNELS", raising=False)
    monkeypatch.delenv("S10_AUDIO_CAPTURE_CHANNEL", raising=False)
    monkeypatch.delenv("S10_AUDIO_DENOISE", raising=False)
    monkeypatch.delenv("S10_AUDIO_DENOISE_MODEL", raising=False)
    monkeypatch.delenv("S10_AUDIO_DENOISE_THREADS", raising=False)
    monkeypatch.delenv("S10_AUDIO_MIC_GAIN", raising=False)
    assert audio._capture_channel_layout({}, "plughw:CARD=Speaker,DEV=0") == (6, 0)
    assert audio._capture_channel_layout({}, "plughw:CARD=USB,DEV=0") == (1, 0)
    assert audio._denoise_settings({}, "plughw:CARD=Speaker,DEV=0") == (
        True, 3.0, str(audio.DEFAULT_DENOISE_MODEL), 2,
    )
    assert audio._denoise_settings({}, "plughw:CARD=USB,DEV=0") == (
        False, 1.0, str(audio.DEFAULT_DENOISE_MODEL), 2,
    )

    monkeypatch.setenv("S10_AUDIO_CAPTURE_CHANNELS", "6")
    monkeypatch.setenv("S10_AUDIO_CAPTURE_CHANNEL", "2")
    monkeypatch.setenv("S10_AUDIO_DENOISE", "0")
    monkeypatch.setenv("S10_AUDIO_DENOISE_MODEL", "/tmp/gtcrn_simple.onnx")
    monkeypatch.setenv("S10_AUDIO_DENOISE_THREADS", "4")
    monkeypatch.setenv("S10_AUDIO_MIC_GAIN", "2.0")
    assert audio._capture_channel_layout({}, "plughw:CARD=Speaker,DEV=0") == (6, 2)
    assert audio._denoise_settings({}, "plughw:CARD=Speaker,DEV=0") == (
        False, 2.0, "/tmp/gtcrn_simple.onnx", 4,
    )

    monkeypatch.setenv("S10_AUDIO_CAPTURE_CHANNEL", "6")
    try:
        audio._capture_channel_layout({}, "plughw:CARD=Speaker,DEV=0")
    except ValueError as exc:
        assert "S10_AUDIO_CAPTURE_CHANNEL" in str(exc)
    else:
        raise AssertionError("expected ValueError for out-of-range capture channel")

    monkeypatch.setenv("S10_AUDIO_DENOISE_THREADS", "0")
    try:
        audio._denoise_settings({}, "plughw:CARD=Speaker,DEV=0")
    except ValueError as exc:
        assert "S10_AUDIO_DENOISE_THREADS" in str(exc)
    else:
        raise AssertionError("expected ValueError for out-of-range denoise threads")


def test_neural_speech_denoiser_reframes_hop_multiples_and_selects_model_kind(monkeypatch, tmp_path):
    audio = _load_audio(monkeypatch)
    created_configs = []

    class FakeSession:
        def __init__(self, cfg):
            created_configs.append(cfg)
            self._buf = []

        def run(self, samples, sample_rate):
            assert sample_rate == 16000
            self._buf.extend(samples)
            # Simulate DPDFNet2's 160-sample STFT hop (does not divide 512).
            emit = (len(self._buf) // 160) * 160
            out = self._buf[:emit]
            del self._buf[:emit]
            return SimpleNamespace(samples=out)

    fake_sherpa = SimpleNamespace(
        OfflineSpeechDenoiserGtcrnModelConfig=lambda model="": SimpleNamespace(kind="gtcrn", model=model),
        OfflineSpeechDenoiserDpdfNetModelConfig=lambda model="": SimpleNamespace(kind="dpdfnet", model=model),
        OfflineSpeechDenoiserModelConfig=lambda **kwargs: SimpleNamespace(**kwargs),
        OnlineSpeechDenoiserConfig=lambda model: SimpleNamespace(model=model),
        OnlineSpeechDenoiser=FakeSession,
    )
    monkeypatch.setattr(audio, "_import_sherpa_onnx", lambda: fake_sherpa)

    dpdf_path = tmp_path / "dpdfnet2.onnx"
    dpdf_path.write_bytes(b"fake-onnx")
    denoiser = audio._NeuralSpeechDenoiser(dpdf_path, output_gain=3.0, num_threads=2)
    denoiser.reset()

    assert len(created_configs) == 1
    assert created_configs[0].model.dpdfnet.model == str(dpdf_path)
    assert created_configs[0].model.gtcrn.model == ""
    assert created_configs[0].model.num_threads == 2
    assert created_configs[0].model.provider == "cpu"

    # 5 input frames of 512 samples (2560 samples) produce hop outputs 480, 480, 480, 480, 640.
    # Re-framing must emit exactly 5 frames of 1024 bytes (512 samples) with 3.0x soft-limited gain.
    emitted = []
    frame_payload = audio.struct.pack("<512h", *([2000] * 512))
    for _ in range(5):
        emitted.extend(denoiser.process_frames(frame_payload))
    assert len(emitted) == 5
    for frame in emitted:
        assert len(frame) == audio.FRAME_BYTES
        samples = audio.struct.unpack("<512h", frame)
        assert all(sample == 6000 for sample in samples)

    # Loud spikes are soft-limited inside valid int16 range without wraparound.
    loud_payload = audio.struct.pack("<512h", *([25000] * 512))
    loud_frames = denoiser.process_frames(loud_payload) + denoiser.process_frames(loud_payload)
    assert loud_frames
    loud_samples = audio.struct.unpack("<512h", loud_frames[0])
    assert all(26000 < sample <= 32767 for sample in loud_samples)

    # GTCRN filenames select the gtcrn model slot instead of dpdfnet.
    gtcrn_path = tmp_path / "gtcrn_simple.onnx"
    gtcrn_path.write_bytes(b"fake-gtcrn")
    gtcrn_denoiser = audio._NeuralSpeechDenoiser(gtcrn_path, output_gain=2.0, num_threads=1)
    gtcrn_denoiser.reset()
    assert created_configs[-1].model.gtcrn.model == str(gtcrn_path)
    assert created_configs[-1].model.dpdfnet.model == ""


def test_mic_start_fails_before_spawning_arecord_when_denoise_model_missing(monkeypatch, tmp_path):
    audio = _load_audio(monkeypatch)
    monkeypatch.setenv("S10_AUDIO_DENOISE_MODEL", str(tmp_path / "missing.onnx"))
    spawned = []

    class Bridge:
        def create_publisher(self, *_args, **_kwargs):
            return SimpleNamespace(publish=lambda _message: None)

    message_module = SimpleNamespace(AudioChunk=object)
    monkeypatch.setitem(sys.modules, "audio_msgs", SimpleNamespace(msg=message_module))
    monkeypatch.setitem(sys.modules, "audio_msgs.msg", message_module)
    monkeypatch.setattr(audio.shutil, "which", lambda _name: "/usr/bin/arecord")
    monkeypatch.setattr(audio.subprocess, "Popen", lambda *args, **kwargs: spawned.append(args))

    plugin = audio.S10MicPlugin({"audio": {}}, "s10_pro", nodes=SimpleNamespace(bridge=Bridge()))
    plugin.mode = "local"
    result = plugin._start_capture()
    assert result["state"] == "error"
    assert "missing.onnx" in result["error"]
    assert spawned == []


def test_mic_capture_uses_bounded_latest_only_queue_and_reports_drops(monkeypatch):
    audio = _load_audio(monkeypatch)
    queue_args = {}
    dropped = {"value": 7}

    class Bridge:
        def create_publisher(self, lane, topic, message_type, **kwargs):
            queue_args.update(lane=lane, topic=topic, message_type=message_type, **kwargs)
            return SimpleNamespace(publish=lambda _message: None)

        def stats(self, lane):
            assert lane == "mic_audio"
            return {"dropped": dropped["value"]}

    class Process:
        def poll(self):
            return None

    class WorkerThread:
        def __init__(self, *_args, **_kwargs):
            pass

        def start(self):
            pass

    message_module = SimpleNamespace(AudioChunk=object)
    monkeypatch.setitem(sys.modules, "audio_msgs", SimpleNamespace(msg=message_module))
    monkeypatch.setitem(sys.modules, "audio_msgs.msg", message_module)
    monkeypatch.setattr(audio.shutil, "which", lambda _name: "/usr/bin/arecord")
    monkeypatch.setattr(audio.subprocess, "Popen", lambda *_args, **_kwargs: Process())
    monkeypatch.setattr(audio.threading, "Thread", WorkerThread)
    monkeypatch.setattr(audio, "_audio_launch", lambda *_args, **_kwargs: (["arecord"], None))

    plugin = audio.S10MicPlugin({"audio": {}}, "s10_pro", nodes=SimpleNamespace(bridge=Bridge()))
    plugin.mode = "local"
    monkeypatch.setattr(plugin._denoiser, "reset", lambda: None)
    assert plugin._start_capture()["state"] == "running"
    assert queue_args["queue_depth"] == 4
    assert queue_args["latest_only"] is True

    dropped["value"] = 10
    status = plugin.dispatch("info", {})
    assert status["frames_dropped"] == 3
    assert status["capture_timestamp_trusted"] is False
    assert status["capture_device"] == "plughw:CARD=Speaker,DEV=0"
    assert status["capture_channels"] == 6
    assert status["capture_channel"] == 0
    assert status["denoise"] is True
    assert status["denoise_model"] == "dpdfnet2.onnx"
    assert status["mic_gain"] == 3.0
    assert status["pcm_peak"] == 0
    assert status["pcm_rms"] == 0.0
    assert status["pcm_window_ms"] == 0
    assert status["pcm_peak_window"] == 0


def test_mic_capture_stamps_frames_from_pipe_arrival(monkeypatch):
    audio = _load_audio(monkeypatch)
    monkeypatch.setenv("S10_AUDIO_DENOISE", "0")

    class AudioChunk:
        def __init__(self):
            self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0))

    message_module = SimpleNamespace(AudioChunk=AudioChunk)
    monkeypatch.setitem(sys.modules, "audio_msgs", SimpleNamespace(msg=message_module))
    monkeypatch.setitem(sys.modules, "audio_msgs.msg", message_module)

    class Stdout:
        def __init__(self):
            interleaved = [
                sample
                for _ in range(512)
                for sample in (7, 200, 100, 100, 0, 0)
            ]
            self.chunks = [audio.struct.pack("<3072h", *interleaved), b""]

        def read(self, _size):
            return self.chunks.pop(0)

    class Stderr:
        def read(self, _size):
            return b""

    class Process:
        def __init__(self):
            self.stdout = Stdout()
            self.stderr = Stderr()
            self.returncode = 0

        def poll(self):
            return 0

    published = []
    plugin = audio.S10MicPlugin({"audio": {}}, "s10_pro", nodes=None)
    plugin._process = Process()
    plugin._publisher = SimpleNamespace(publish=published.append)
    plugin._capture_loop()

    assert len(published) == 1
    assert published[0].format == audio.AUDIO_FORMAT
    assert len(published[0].data) == 1024
    assert plugin._pcm_peak == 7
    assert plugin._pcm_rms == 7.0
    assert plugin._pcm_nonzero_ratio == 1.0
    info = plugin.dispatch("info", {})
    assert info["pcm_peak_window"] == 7
    assert info["pcm_rms_window"] == 7.0
    assert info["pcm_nonzero_ratio_window"] == 1.0
    assert info["pcm_window_ms"] == 32
    stamp = published[0].header.stamp
    assert stamp.sec > 0
    assert 0 <= stamp.nanosec < 1_000_000_000


def test_build_plugins_registers_audio_cards_for_pro_only(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location("s10_pro_device_audio_test", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(device)

    class Native:
        def __init__(self, _config):
            pass

    monkeypatch.setattr(device, "BasicServerClient", Native)
    pro = device.build_plugins({"model_variant": "pro"})
    standard = device.build_plugins({"model_variant": "standard"})
    assert {type(plugin).__name__ for plugin in pro} >= {"S10MicPlugin", "S10SpeakerPlugin"}
    expected_prefixes = {
        "S10LocoServoPlugin": "loco_servo",
        "S10ControlledSpatialPlugin": "controlled_spatial",
        "S10MicPlugin": "mic",
        "S10SpeakerPlugin": "speaker",
    }
    for plugin in pro:
        expected = expected_prefixes.get(type(plugin).__name__)
        if expected:
            assert plugin.PREFIX == expected
            assert plugin.get_tool()["name"] == expected
    assert not {type(plugin).__name__ for plugin in standard} & {"S10MicPlugin", "S10SpeakerPlugin"}


def test_speaker_discards_invalid_and_tts_eof_frames(monkeypatch):
    audio = _load_audio(monkeypatch)
    plugin = audio.S10SpeakerPlugin({"audio": {}})
    plugin._stop = threading.Event()
    plugin._process = SimpleNamespace(poll=lambda: None, stdin=SimpleNamespace(writes=[]))
    plugin._process.stdin.write = lambda payload: plugin._process.stdin.writes.append(payload)

    class Subscriber:
        def __init__(self):
            self.items = [
                (audio.AUDIO_FORMAT, b"\x00\x01" * 32),
                ("pcm_16k_16bit_mono", b"\x02\x03" * 32),
                ("audio/pcm-48k", b"\x00\x01" * 32),
                (audio.AUDIO_FORMAT, audio.AUDIO_EOF_MAGIC),
                (audio.AUDIO_FORMAT, b"\x00"),
                None,
            ]

        def get(self, timeout):
            item = self.items.pop(0)
            if item is None:
                plugin._stop.set()
            return item

        def is_alive(self):
            return True

    plugin._subscriber = Subscriber()
    plugin._playback_loop()
    assert plugin._process.stdin.writes == [b"\x00\x01" * 32, b"\x02\x03" * 32]
    assert plugin._frames == 2
    assert plugin._dropped == 3


def test_speaker_cleans_up_player_when_audio_subscriber_dies(monkeypatch):
    audio = _load_audio(monkeypatch)
    plugin = audio.S10SpeakerPlugin({"audio": {}})
    plugin._stop = threading.Event()

    class Stream:
        closed = False

        def close(self):
            self.closed = True

    class Process:
        returncode = None

        def __init__(self):
            self.stdin = Stream()
            self.stderr = Stream()
            self.terminated = False

        def poll(self):
            return self.returncode

        def terminate(self):
            self.terminated = True
            self.returncode = -15

        def wait(self, timeout):
            return self.returncode

    class Subscriber:
        stopped = False

        def is_alive(self):
            return False

        def stop(self):
            self.stopped = True

    process, subscriber = Process(), Subscriber()
    plugin._process, plugin._subscriber = process, subscriber
    plugin._topic = "/remote_control/mic"

    plugin._playback_loop()

    status = plugin.dispatch("info", {})
    assert status["state"] == "idle"
    assert status["input_topic"] is None
    assert status["last_error"] == "Core-domain audio subscriber exited"
    assert process.terminated
    assert process.stdin.closed and process.stderr.closed
    assert subscriber.stopped
