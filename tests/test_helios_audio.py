"""Helios mic / speaker cards: channel extraction, lifecycle, line-out handling."""

import array
import io
import threading
import time

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.audio import (AUDIO_FORMAT, FRAME_MS, FRAME_SAMPLES, HeliosMic, HeliosSpeaker,
                                pick_channel)


def interleaved(frames, channels):
    """frames[i][c] -> S16_LE interleaved bytes."""
    data = array.array("h")
    for frame in frames:
        data.extend(frame)
    assert all(len(f) == channels for f in frames)
    return data.tobytes()


def test_pick_channel_extracts_one_channel():
    raw = interleaved([[c * 100 + i for c in range(8)] for i in range(4)], 8)
    mono = array.array("h")
    mono.frombytes(pick_channel(raw, 8, 2))
    assert list(mono) == [200, 201, 202, 203]
    with pytest.raises(ValueError):
        pick_channel(raw, 8, 8)
    with pytest.raises(ValueError):
        pick_channel(raw[:-1], 8, 0)


class FakeRos:
    def __init__(self):
        self.published = []
        self.subscriptions = {}
        self.closed = 0

    def publisher(self, topic):
        self.topic = topic
        return self.published.append

    def subscribe(self, topic, callback):
        self.subscriptions[topic] = callback
        return lambda: self.subscriptions.pop(topic, None)

    def close(self):
        self.closed += 1


class FakeCapture:
    """arecord stand-in: serves a fixed byte stream then EOF (or blocks until killed)."""

    def __init__(self, data, block=False):
        self.stdout = io.BytesIO(data)
        self.stderr = io.BytesIO(b"")
        self._block = block
        self._done = threading.Event()
        self.returncode = None
        self.terminated = 0
        if block:
            stream, event = self.stdout, self._done

            class Blocking:
                def read(self, n):
                    chunk = stream.read(n)
                    if chunk:
                        return chunk
                    event.wait(5)
                    return b""
            self.stdout = Blocking()

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated += 1
        self.returncode = -15
        self._done.set()

    def wait(self, timeout=None):
        return self.returncode

    def kill(self):
        self.terminate()


def wait_for(predicate, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def test_mic_publishes_selected_channel_frames_and_stops():
    frames = [[c * 1000 + (i % 100) for c in range(8)] for i in range(FRAME_SAMPLES * 3)]
    processes = []

    def popen(cmd, **kwargs):
        assert cmd[:3] == ["arecord", "-q", "-D"] and "-c" in cmd and cmd[cmd.index("-c") + 1] == "8"
        processes.append(FakeCapture(interleaved(frames, 8), block=True))
        return processes[-1]

    ros = FakeRos()
    mic = HeliosMic({"mic_channel": 5}, "rokae_helios", ros=ros, popen=popen)
    [definition] = mic.get_tools()
    assert definition["name"] == "mic" and definition["type"] == "sensor"
    assert definition["topic_out"][0]["format"] == AUDIO_FORMAT
    assert mic.dispatch("start", {})["state"] == "running"
    assert ros.topic == "/rokae_helios/audio/mic"
    assert wait_for(lambda: len(ros.published) == 3)
    first = array.array("h")
    first.frombytes(ros.published[0])
    assert len(first) == FRAME_SAMPLES and first[0] == 5000 and first[1] == 5001
    assert mic.dispatch("start", {})["state"] == "running" and len(processes) == 1  # idempotent
    assert mic.dispatch("stop", {})["state"] == "idle"
    assert processes[0].terminated == 1
    assert mic.dispatch("info", {})["frames"] == 3


def test_mic_reports_arecord_failure():
    def popen(cmd, **kwargs):
        p = FakeCapture(b"")
        p.returncode = 1
        p.stderr = io.BytesIO(b"arecord: audio open error: Device or resource busy")
        return p

    mic = HeliosMic({}, ros=FakeRos(), popen=popen)
    mic.dispatch("start", {})
    assert wait_for(lambda: mic.dispatch("info", {})["last_error"])
    assert "busy" in mic.dispatch("info", {})["last_error"]


def test_mic_keeps_capturing_while_arecord_writes_overruns_to_stderr():
    # arecord prints every overrun on stderr while it runs; if that pipe is only read after
    # EOF it fills (64 KiB), arecord blocks and frames stop though the process looks alive.
    import os
    out_r, out_w = os.pipe()
    err_r, err_w = os.pipe()
    frame = interleaved([[c for c in range(8)]] * FRAME_SAMPLES, 8)

    def arecord():
        for _ in range(2000):  # ~100 KiB of diagnostics, more than a pipe holds
            os.write(err_w, b"overrun!!! (at least 1.234 ms long)\n" + b" " * 12)
        os.close(err_w)
        for _ in range(3):
            os.write(out_w, frame)
        os.close(out_w)
    writer = threading.Thread(target=arecord, daemon=True)

    def popen(cmd, **kwargs):
        p = FakeCapture(b"")
        p.stdout = os.fdopen(out_r, "rb", buffering=0)
        p.stderr = os.fdopen(err_r, "rb", buffering=0)
        writer.start()
        return p

    ros = FakeRos()
    mic = HeliosMic({}, ros=ros, popen=popen)
    mic.dispatch("start", {})
    try:
        assert wait_for(lambda: len(ros.published) == 3, timeout=3)
        assert wait_for(lambda: mic.dispatch("info", {})["overruns"] == 2000)  # the drain may lag a pipe-full
    finally:
        mic.dispatch("stop", {})
        try:
            os.close(err_w)
        except OSError:
            pass


def test_mic_rejects_bad_channel_config():
    with pytest.raises(ValueError):
        HeliosMic({"mic_channels": 8, "mic_channel": 9}, ros=FakeRos())


class FakePlayback:
    def __init__(self):
        self.stdin = io.BytesIO()
        self.stdin.close = lambda: None
        self.stderr = io.BytesIO(b"")
        self.returncode = None
        self.waited = 0

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.waited += 1
        self.returncode = 0
        return 0

    def kill(self):
        self.returncode = -9


class FakeMixer:
    def __init__(self, on=False):
        self.on = on
        self.history = []
        self.volume = 79

    def get(self):
        return self.on

    def set(self, on):
        self.on = on
        self.history.append(on)

    def get_volume(self):
        return {"volume": self.volume, "volume_db": None}

    def set_volume(self, percent):
        self.volume = percent
        return self.get_volume()


def speaker(mixer):
    processes = []

    def popen(cmd, **kwargs):
        assert cmd[:3] == ["aplay", "-q", "-D"] and cmd[cmd.index("-r") + 1] == "16000"
        assert cmd[cmd.index("-c") + 1] == "2"
        processes.append(FakePlayback())
        return processes[-1]

    ros = FakeRos()
    # Warm-up off: these tests look at the queue right after start (see the warm-up tests).
    return (HeliosSpeaker({"speaker_preroll_ms": 0}, ros=ros, popen=popen, mixer=mixer),
            ros, processes)


def test_speaker_plays_input_topic_and_restores_muted_line_out():
    mixer = FakeMixer(on=False)
    spk, ros, processes = speaker(mixer)
    [definition] = spk.get_tools()
    assert definition["name"] == "speaker" and definition["topic_in"][0]["format"] == AUDIO_FORMAT
    with pytest.raises(ValueError, match="input_topic"):
        spk.dispatch("start", {})
    status = spk.dispatch("start", {"input_topic": "/perception/tts/audio"})
    assert status["state"] == "ready" and status["playing"] is True and mixer.on is True
    callback = ros.subscriptions["/perception/tts/audio"]
    callback(AUDIO_FORMAT, b"\x01\x00" * FRAME_SAMPLES)
    callback("audio/mp3", b"xx")  # rejected, not played
    stereo = b"\x01\x00" * FRAME_SAMPLES * 2  # L/R; keep-alive silence may precede it
    assert wait_for(lambda: processes[0].stdin.getvalue().endswith(stereo))
    assert "unsupported" in spk.dispatch("info", {})["last_error"]
    assert spk.dispatch("stop", {})["state"] == "idle"
    assert mixer.on is False and mixer.history == [True, False]
    assert "/perception/tts/audio" not in ros.subscriptions


def test_speaker_leaves_line_out_on_if_it_was_already_on():
    mixer = FakeMixer(on=True)
    spk, _, _ = speaker(mixer)
    spk.dispatch("start", {"input_topic": "/a"})
    spk.dispatch("stop", {})
    assert mixer.on is True and mixer.history == []


def test_speaker_switches_topic_and_bounds_its_queue():
    spk, ros, processes = speaker(FakeMixer())
    spk.dispatch("start", {"input_topic": "/a"})
    spk.dispatch("start", {"input_topic": "/b"})
    assert "/a" not in ros.subscriptions and "/b" in ros.subscriptions and len(processes) == 2
    spk._writer = None  # freeze the writer: queue fills and drops oldest instead of blocking
    for _ in range(200):  # 200 whole frames into a 94-frame queue
        ros.subscriptions["/b"](AUDIO_FORMAT, b"\x00\x00" * FRAME_SAMPLES)
    assert spk.dispatch("info", {})["dropped"] > 0
    spk.dispatch("stop", {})


def test_bundle_routes_mic_and_speaker():
    mic = HeliosMic({}, ros=FakeRos(), popen=lambda *a, **k: FakeCapture(b"", block=True))
    spk, _, _ = speaker(FakeMixer())
    bundle = DriverBundle([mic, spk])
    assert bundle.dispatch("mic", {"action": "info"})["state"] == "idle"
    assert bundle.dispatch("speaker", {"action": "info"})["state"] == "idle"


def test_ros_audio_reuses_one_publisher_per_topic():
    from types import SimpleNamespace
    from rokae.helios.audio import RosAudio

    created = []

    class Node:
        def create_publisher(self, *args):
            created.append(args[1])
            return SimpleNamespace(publish=lambda m: None)

    ros = RosAudio(None, "helios_mic")
    ros._ensure_node = lambda: Node()
    ros._qos = lambda: None
    import sys, types
    msg = types.ModuleType("audio_msgs.msg")
    msg.AudioChunk = object
    sys.modules.setdefault("audio_msgs", types.ModuleType("audio_msgs"))
    sys.modules["audio_msgs.msg"] = msg
    try:
        first = ros.publisher("/a")
        assert ros.publisher("/a") is first and created == ["/a"]
        ros.publisher("/b")
        assert created == ["/a", "/b"]
    finally:
        sys.modules.pop("audio_msgs.msg", None)
        sys.modules.pop("audio_msgs", None)


def test_mono_to_stereo_duplicates_samples():
    from rokae.helios.audio import mono_to_stereo
    mono = array.array("h", [1, -2, 300])
    stereo = array.array("h")
    stereo.frombytes(mono_to_stereo(mono.tobytes()))
    assert list(stereo) == [1, 1, -2, -2, 300, 300]


def test_speaker_rejects_bad_channel_config():
    with pytest.raises(ValueError):
        HeliosSpeaker({"speaker_channels": 3}, ros=FakeRos(), mixer=FakeMixer())


def test_speaker_uses_small_alsa_buffer_and_bounded_queue():
    spk, ros, processes = speaker(FakeMixer())
    spk.dispatch("start", {"input_topic": "/a"})
    assert "--buffer-time=64000" in spk._command() and "--period-time=16000" in spk._command()
    assert spk._queue.maxsize == 94  # 3000 ms / 32 ms, rounded up
    spk.dispatch("stop", {})
    with pytest.raises(ValueError):
        HeliosSpeaker({"speaker_buffer_ms": 10}, ros=FakeRos(), mixer=FakeMixer())



def test_speaker_prerolls_silence_only_after_a_pause():
    now = [0.0]
    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        return processes[-1]
    spk = HeliosSpeaker({"speaker_keep_alive": False}, ros=FakeRos(), popen=popen, mixer=FakeMixer(),
                        clock=lambda: now[0])
    ros = spk._ros
    spk.dispatch("start", {"input_topic": "/a"})
    frame = b"\x01\x00" * FRAME_SAMPLES
    stereo = b"\x01\x00" * FRAME_SAMPLES * 2
    preroll = bytes(16000 * 300 // 1000 * 2 * 2)
    ros.subscriptions["/a"](AUDIO_FORMAT, frame)
    assert wait_for(lambda: processes[0].stdin.getvalue() == preroll + stereo)
    now[0] = 0.03  # continuous speech: no silence inserted
    ros.subscriptions["/a"](AUDIO_FORMAT, frame)
    assert wait_for(lambda: processes[0].stdin.getvalue() == preroll + stereo * 2)
    now[0] = 2.0  # after a pause the amplifier is off again: preroll once more
    ros.subscriptions["/a"](AUDIO_FORMAT, frame)
    assert wait_for(lambda: processes[0].stdin.getvalue() == (preroll + stereo * 2) + preroll + stereo)
    spk.dispatch("stop", {})
    with pytest.raises(ValueError):
        HeliosSpeaker({"speaker_preroll_ms": 5000}, ros=FakeRos(), mixer=FakeMixer())


def test_service_allows_alsa_through_a_read_only_dev_bind():
    import re
    from pathlib import Path
    service = (Path(__file__).resolve().parents[1] / "rokae/helios/deploy/service.yml").read_text()
    rules = re.findall(r'"c (\d+:[\d*]+) rw"', service)
    assert "116:*" in rules  # every ALSA card: the USB mic array enumerates late and renumbers
    # Besides ALSA only the camera/IMU V4L2 nodes and capture-vi channels (tested in test_helios_camera).
    assert {rule.split(":")[0] for rule in rules} == {"81", "504", "116"}
    assert "- /dev:/dev:ro" in service
    assert not re.search(r"^\s*(devices|privileged):", service, re.M)
    # Only NET_RAW is added, for the home card's VMR runtime.
    assert re.findall(r"^\s*cap_add:.*$", service, re.M) == ["  cap_add: [NET_RAW]"]


def test_speaker_start_declares_input_topic():
    spk, _, _ = speaker(FakeMixer())
    schema = spk.get_tools()[0]["inputSchema"]
    assert schema["x-action-params"]["start"]["params"] == ["input_topic"]
    assert schema["x-resource"] == "mouth"


def test_speaker_restart_after_aplay_exit_keeps_one_subscription():
    callbacks = []

    class CountingRos(FakeRos):
        def subscribe(self, topic, callback):
            callbacks.append(callback)
            return lambda: callbacks.remove(callback)

    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        return processes[-1]

    mixer = FakeMixer(on=False)
    spk = HeliosSpeaker({"speaker_preroll_ms": 0}, ros=CountingRos(), popen=popen, mixer=mixer)
    spk.dispatch("start", {"input_topic": "/tts"})
    processes[0].returncode = 1  # aplay died (device busy, unplugged...)
    assert spk.dispatch("info", {})["state"] == "idle"
    assert spk.dispatch("start", {"input_topic": "/tts"})["state"] == "ready"
    assert len(callbacks) == 1 and len(processes) == 2
    callbacks[0](AUDIO_FORMAT, b"\x02\x00" * FRAME_SAMPLES)
    assert wait_for(lambda: processes[1].stdin.getvalue() == b"\x02\x00" * FRAME_SAMPLES * 2)  # written once (L/R)
    assert processes[0].stdin.getvalue() == b""
    spk.dispatch("stop", {})
    assert callbacks == [] and mixer.on is False


def test_speaker_cleans_up_when_aplay_breaks_during_playback():
    # Device removed / ALSA error: the writer's next write raises. The card must release the
    # subscription and the process and switch the factory-muted line-out back off by itself,
    # not only when an operator calls stop or start again.
    class BrokenStdin:
        def write(self, data):
            raise BrokenPipeError(32, "Broken pipe")

        def close(self):
            pass

    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        processes[-1].stdin = BrokenStdin()
        return processes[-1]

    ros, mixer = FakeRos(), FakeMixer(on=False)
    spk = HeliosSpeaker({"speaker_preroll_ms": 0}, ros=ros, popen=popen, mixer=mixer)
    spk.dispatch("start", {"input_topic": "/tts"})
    ros.subscriptions.get("/tts", lambda *a: None)(AUDIO_FORMAT, b"\x01\x00" * FRAME_SAMPLES)
    assert wait_for(lambda: mixer.on is False and "/tts" not in ros.subscriptions)
    assert mixer.history == [True, False]
    assert processes[0].waited == 1
    info = spk.dispatch("info", {})
    assert info["state"] == "idle" and "aplay stopped" in info["last_error"]
    assert "topic_in" not in info
    # A later start works normally and stop has nothing left to undo.
    processes.clear()
    assert spk.dispatch("start", {"input_topic": "/tts"})["state"] == "ready"
    spk.dispatch("stop", {})
    assert mixer.on is False


def test_speaker_without_keep_alive_cleans_up_when_aplay_exits_while_idle():
    # Without keep-alive nothing is written while the queue is empty, so no write fails when
    # aplay dies: the writer must notice the exit itself and release the subscription and the
    # line-out, instead of waiting for the next audio message.
    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        return processes[-1]

    ros, mixer = FakeRos(), FakeMixer(on=False)
    spk = HeliosSpeaker({"speaker_keep_alive": False}, ros=ros, popen=popen, mixer=mixer)
    spk.dispatch("start", {"input_topic": "/tts"})
    assert mixer.on is True
    processes[0].returncode = 1  # aplay exits; no audio arrives
    assert wait_for(lambda: mixer.on is False and "/tts" not in ros.subscriptions)
    info = spk.dispatch("info", {})
    assert info["state"] == "idle" and "aplay exited with code 1" in info["last_error"]
    assert processes[0].stdin.getvalue() == b""  # no silence written with keep-alive off


def test_speaker_splits_large_chunks_so_the_queue_bounds_delay():
    spk, ros, processes = speaker(FakeMixer())
    spk.dispatch("start", {"input_topic": "/tts"})
    spk._writer = None  # freeze the writer so the queue is not drained
    callback = ros.subscriptions["/tts"]
    data = b"\x00\x00" * (16000 * 4 + 100)  # one 4 s chunk: 125 whole frames and a partial tail
    callback(AUDIO_FORMAT, data)
    queued = spk._queue.qsize()
    assert queued == spk._queue_frames  # ~3 s of 32 ms frames, not 4 s in one slot
    assert spk.dispatch("info", {})["dropped"] == 125 - queued  # 125 frames in, rest dropped
    frames = list(spk._queue.queue)
    assert all(len(f) == FRAME_SAMPLES * 2 for f in frames)  # whole 32 ms frames, newest kept
    assert len(spk._partial) == len(data) % (FRAME_SAMPLES * 2)  # the tail waits for more
    spk.dispatch("stop", {})


class RecordingStdin:
    """aplay stdin that records each write; optionally blocks each write until released."""

    def __init__(self, gated=False):
        self.writes = []
        self.entered = 0  # writes started (a gated write blocks after this is counted)
        self.gate = threading.Semaphore(0) if gated else None

    def write(self, data):
        self.entered += 1
        if self.gate is not None:
            self.gate.acquire()
        self.writes.append(bytes(data))

    def close(self):
        pass


def speaker_with(stdin, config=None, clock=time.monotonic):
    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        processes[-1].stdin = stdin
        return processes[-1]
    # Amplifier warm-up off unless a test is about it: these tests follow frames from the start.
    config = {"speaker_preroll_ms": 0, **(config or {})}
    spk = HeliosSpeaker(config, ros=FakeRos(), popen=popen, mixer=FakeMixer(), clock=clock)
    return spk, spk._ros, processes


def test_mic_uses_32_ms_alsa_periods_instead_of_default_batches():
    cmd = HeliosMic({}, ros=FakeRos())._command()
    assert "--period-time=32000" in cmd and "--buffer-time=256000" in cmd


def test_speaker_keep_alive_feeds_silence_and_never_prepends_preroll():
    stdin = RecordingStdin()
    spk, ros, _ = speaker_with(stdin)
    spk.dispatch("start", {"input_topic": "/a"})
    assert wait_for(lambda: spk.dispatch("info", {})["silence_frames"] >= 2)
    stereo = b"\x01\x00" * FRAME_SAMPLES * 2
    ros.subscriptions["/a"](AUDIO_FORMAT, b"\x01\x00" * FRAME_SAMPLES)
    assert wait_for(lambda: stereo in stdin.writes)
    # Every write is one 32 ms frame: no 300 ms pre-roll block is put in front of live audio.
    assert {len(w) for w in stdin.writes} == {len(stereo)}
    spk.dispatch("stop", {})


def _frame(value):
    return array.array("h", [value] * FRAME_SAMPLES).tobytes()


def _write_one(spk, stdin, now, at):
    """Let the writer finish its blocked write and start the next one at clock time `at`."""
    entered = stdin.entered
    now[0] = at
    stdin.gate.release()
    assert wait_for(lambda: stdin.entered > entered)


def _gated_speaker():
    now = [0.0]
    stdin = RecordingStdin(gated=True)
    # Backlog trimming is for live talk-through (remote_mic); "/a" is made live here, with a
    # queue wide enough for these sequences and without the quiet-frame skipping.
    config = {"speaker_live_topics": ["/a"], "speaker_live_queue_ms": 400,
              "speaker_live_quiet_peak": 0}
    spk, ros, _ = speaker_with(stdin, config, clock=lambda: now[0])
    spk.dispatch("start", {"input_topic": "/a"})
    assert wait_for(lambda: stdin.entered == 1)  # keep-alive silence blocked in write at t=0
    return spk, ros, stdin, now


def test_speaker_drops_a_standing_backlog_below_the_old_200_ms_limit():
    # Each late browser burst is bridged with silence and leaves the audio that much later for
    # good. A standing 160 ms backlog never crossed the old 200 ms trigger, so it stayed.
    spk, ros, stdin, now = _gated_speaker()
    for i in range(6):
        ros.subscriptions["/a"](AUDIO_FORMAT, _frame(1000 + i))
    t = 0.0
    for i in range(6, 100):  # one frame in per frame out: the queue stands at 5 frames (160 ms)
        t += FRAME_MS / 1000
        _write_one(spk, stdin, now, t)
        ros.subscriptions["/a"](AUDIO_FORMAT, _frame(1000 + i))
    info = spk.dispatch("info", {})
    assert info["trimmed"] >= 2 and info["queue_ms"] <= 64 + FRAME_MS
    for _ in range(110):
        stdin.gate.release()
    spk.dispatch("stop", {})


def test_speaker_drops_the_quietest_frames_and_keeps_order():
    spk, ros, stdin, now = _gated_speaker()
    values = [1000, 1001, 5, 6, 7, 8, 9, 10, 11, 12, 1002, 1003]
    for v in values:
        ros.subscriptions["/a"](AUDIO_FORMAT, _frame(v))
    _write_one(spk, stdin, now, 1.0)  # takes 1000; window restarts with 11 frames waiting
    _write_one(spk, stdin, now, 2.1)  # takes 1001; 320 ms stood for 1.1 s: drop 8 frames to 64 ms
    info = spk.dispatch("info", {})
    assert info["trimmed"] == 8 and info["queue_ms"] == 64
    for _ in range(40):
        stdin.gate.release()
    assert wait_for(lambda: len(stdin.writes) >= 5)
    played = [array.array("h", w)[0] for w in stdin.writes if any(w)]
    assert played == [1000, 1001, 1002, 1003]
    spk.dispatch("stop", {})


def test_speaker_lets_browser_bursts_through_untrimmed():
    # 256 ms bursts every 256 ms: the queue swings from 224 ms to empty, which is not delay.
    spk, ros, stdin, now = _gated_speaker()
    t = 0.0
    for burst in range(6):
        for i in range(8):
            ros.subscriptions["/a"](AUDIO_FORMAT, _frame(100 + burst * 8 + i))
        for _ in range(8):
            t += FRAME_MS / 1000
            _write_one(spk, stdin, now, t)
    info = spk.dispatch("info", {})
    assert info["trimmed"] == 0 and info["max_queue_ms"] >= 224
    for _ in range(20):
        stdin.gate.release()
    spk.dispatch("stop", {})


def test_speaker_volume_actions_and_start_volume():
    mixer = FakeMixer()
    spk = HeliosSpeaker({"speaker_volume": 60}, ros=FakeRos(), popen=lambda *a, **k: FakePlayback(), mixer=mixer)
    actions = spk.get_tools()[0]["inputSchema"]["x-action-params"]
    assert actions["set_volume"]["params"] == ["volume"] and actions["get_volume"]["params"] == []
    assert spk.dispatch("get_volume", {})["volume"] == 79
    spk.dispatch("start", {"input_topic": "/a"})
    assert mixer.volume == 60  # configured start volume
    assert spk.dispatch("set_volume", {"volume": 35})["volume"] == 35 and mixer.volume == 35
    for bad in (101, -1, "50", True, float("nan"), None):
        with pytest.raises(ValueError):
            spk.dispatch("set_volume", {"volume": bad})
    spk.dispatch("stop", {})
    with pytest.raises(ValueError):
        HeliosSpeaker({"speaker_volume": 150}, ros=FakeRos(), mixer=FakeMixer())


def test_speaker_restores_line_out_when_start_volume_fails():
    class RejectingMixer(FakeMixer):
        def set_volume(self, percent):
            raise RuntimeError("volume control rejected")

    mixer = RejectingMixer(on=False)
    started = []
    spk = HeliosSpeaker({"speaker_volume": 60}, ros=FakeRos(),
                        popen=lambda *a, **k: started.append(1) or FakePlayback(), mixer=mixer)
    with pytest.raises(RuntimeError):
        spk.dispatch("start", {"input_topic": "/a"})
    assert mixer.on is False and mixer.history == [True, False]  # switched on, then restored
    assert started == []  # aplay was never started


def test_audio_cards_return_none_for_unknown_actions():
    spk = HeliosSpeaker({}, ros=FakeRos(), popen=lambda *a, **k: FakePlayback(), mixer=FakeMixer())
    assert spk.dispatch("dance", {}) is None
    assert HeliosMic({}, ros=FakeRos(), popen=lambda *a, **k: None).dispatch("dance", {}) is None
    assert spk.dispatch("stop", {})["playing"] is False


def test_amixer_sets_the_volume_on_dac1_not_on_the_line_out_switch():
    # On the robot LOUT takes DAC L1/R1 directly; the CVB-RT OUT volume sits behind an OUT
    # mixer whose inputs are all off, so set_volume on it changed nothing audible.
    from types import SimpleNamespace
    from rokae.helios.audio import Amixer
    calls = []
    out = "Simple mixer control 'CVB-RT DAC1',0\n  Front Left: Playback 132 [50%] [-16.13dB]\n"

    def run(cmd, **kwargs):
        calls.append(cmd)
        return SimpleNamespace(returncode=0, stdout=out, stderr="")
    mixer = Amixer("APE", "CVB-RT OUT", "CVB-RT DAC1", run=run)
    assert mixer.get_volume() == {"volume": 50, "volume_db": -16.13}
    mixer.set_volume(50)
    assert ["amixer", "-q", "-M", "-c", "APE", "sset", "CVB-RT DAC1", "50%"] in calls
    assert ["amixer", "-M", "-c", "APE", "sget", "CVB-RT DAC1"] in calls
    assert not any("CVB-RT OUT" in cmd and "sset" in cmd and "50%" in cmd for cmd in calls)
    mixer.set(True)  # the switch stays on the line-out control
    assert ["amixer", "-q", "-c", "APE", "sset", "CVB-RT OUT", "on"] in calls


def test_speaker_uses_dac1_for_volume_by_default():
    from rokae.helios.audio import Amixer
    spk = HeliosSpeaker({}, ros=FakeRos())
    assert isinstance(spk._mixer, Amixer)
    assert spk._mixer.control == "CVB-RT OUT" and spk._mixer.volume_control == "CVB-RT DAC1"


def test_ros_audio_spins_its_own_executor(monkeypatch):
    import sys, types
    from types import SimpleNamespace
    from rokae.helios.audio import RosAudio
    events = []

    class Executor:
        def __init__(self, context):
            events.append(("executor", context))
        def add_node(self, node):
            events.append("add")
        def spin(self):
            events.append("spin")
        def shutdown(self, timeout_sec=None):
            events.append("shutdown")

    class Node:
        def __init__(self, name, context):
            events.append(("node", name))
        def destroy_node(self):
            events.append("destroy")
    monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.executors", SimpleNamespace(SingleThreadedExecutor=Executor))
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=Node))
    shared = SimpleNamespace(add_node=lambda n: events.append("shared"))
    ros = RosAudio(SimpleNamespace(ctx_core="ctx", executor_core=shared), "helios_speaker")
    ros._ensure_node()
    assert wait_for(lambda: "spin" in events)
    assert ("executor", "ctx") in events and "shared" not in events
    ros.close()
    assert "shutdown" in events and "destroy" in events


def _gated_live_speaker(config=None):
    now = [0.0]
    stdin = RecordingStdin(gated=True)
    # Marker frames are quiet (values ~100-200): keep quiet-frame skipping out of these tests.
    config = {"speaker_live_quiet_peak": 0, **(config or {})}
    spk, ros, _ = speaker_with(stdin, config=config, clock=lambda: now[0])
    spk.dispatch("start", {"input_topic": "/remote_control/mic"})
    assert wait_for(lambda: stdin.entered == 1)
    return spk, ros.subscriptions["/remote_control/mic"], stdin, now


def test_speaker_live_mode_caps_remote_mic_delay_at_one_burst():
    spk, mic, stdin, now = _gated_live_speaker()
    info = spk.dispatch("info", {})
    assert info["live"] is True and info["queue_limit_ms"] == 288
    for i in range(8):  # one 256 ms browser burst fits whole
        mic(AUDIO_FORMAT, _frame(100 + i))
    assert spk.dispatch("info", {})["dropped"] == 0
    _write_one(spk, stdin, now, 0.032)  # takes frame 100; 7 still waiting
    for i in range(8):  # the next burst arrives early: the oldest go at once, not after a second
        mic(AUDIO_FORMAT, _frame(200 + i))
    info = spk.dispatch("info", {})
    assert info["queue_ms"] == 288 and info["dropped"] == 6 and info["trimmed"] == 0
    for _ in range(30):
        stdin.gate.release()
    assert wait_for(lambda: sum(1 for w in stdin.writes if any(w)) >= 10)
    played = [array.array("h", w)[0] for w in stdin.writes if any(w)]
    assert played == [100, 107] + list(range(200, 208))  # newest audio kept, in order
    assert spk.dispatch("stop", {})["live"] is False


def test_speaker_live_queue_is_configurable_and_other_topics_keep_the_full_queue():
    spk, mic, stdin, now = _gated_live_speaker({"speaker_live_queue_ms": 96})
    assert spk.dispatch("info", {})["queue_limit_ms"] == 96
    for i in range(8):
        mic(AUDIO_FORMAT, _frame(100 + i))
    assert spk.dispatch("info", {})["dropped"] == 5
    for _ in range(20):
        stdin.gate.release()
    spk.dispatch("stop", {})
    plain, _, _ = speaker(FakeMixer())
    info = plain.dispatch("start", {"input_topic": "/perception/tts/audio"})
    assert info["live"] is False and info["queue_limit_ms"] >= 400
    plain.dispatch("stop", {})
    with pytest.raises(ValueError, match="speaker_live_queue_ms"):
        HeliosSpeaker({"speaker_live_queue_ms": 10}, ros=FakeRos(), mixer=FakeMixer())
    custom = HeliosSpeaker({"speaker_live_topics": "/my/mic"}, ros=FakeRos(), mixer=FakeMixer())
    assert custom._live_topics == {"/my/mic"}


def _pipe_speaker(stderr=b"", config=None):
    """Speaker whose aplay stdin is a real pipe that nobody reads: aplay blocked on a full
    ALSA buffer, which is where it sits whenever its buffer is fed."""
    import os
    reads = []  # read end of each aplay's pipe, newest last

    def popen(cmd, **kwargs):
        read_fd, write_fd = os.pipe()
        reads.append(read_fd)
        process = FakePlayback()
        process.stdin = os.fdopen(write_fd, "wb", buffering=0)
        process.stderr = io.BytesIO(stderr)
        return process
    config = {"speaker_preroll_ms": 0, **(config or {})}
    spk = HeliosSpeaker(config, ros=FakeRos(), popen=popen, mixer=FakeMixer())
    return spk, reads


def _release(spk, reads):
    import os
    for fd in reads:
        try:
            os.read(fd, 1 << 20)  # let a writer blocked on a full pipe (old code) finish
        except OSError:
            pass
    spk.dispatch("stop", {})
    for fd in reads:
        os.close(fd)


def _unread(fd):
    import fcntl
    import struct
    import termios
    return struct.unpack("i", fcntl.ioctl(fd, termios.FIONREAD, b"\0\0\0\0"))[0]


def test_keep_alive_silence_does_not_fill_the_aplay_pipe():
    # Silence was written on every 32 ms timeout whether or not aplay had read the last one, so
    # the 64 KiB stdin pipe filled with ~1 s of silence and every word waited behind it (the
    # remote_mic -> speaker delay measured on the robot was ~2 s). The queue showed none of it.
    import os
    spk, reads = _pipe_speaker()
    spk.dispatch("start", {"input_topic": "/remote_control/mic"})
    read_fd = reads[-1]
    try:
        time.sleep(0.5)
        frame = FRAME_SAMPLES * 2 * 2  # one 32 ms stereo frame
        assert _unread(read_fd) <= frame
        assert spk.dispatch("info", {})["pipe_ms"] <= FRAME_MS
    finally:
        _release(spk, reads)


def test_aplay_pipe_is_shrunk_and_audio_waits_in_the_queue_not_the_pipe():
    # While aplay has not read the last frame, new audio stays in the queue, where the live cap
    # and the backlog trimming can act on it.
    import fcntl
    import os
    spk, reads = _pipe_speaker()
    spk.dispatch("start", {"input_topic": "/remote_control/mic"})
    read_fd = reads[-1]
    try:
        assert wait_for(lambda: _unread(read_fd) > 0)  # keep-alive frame waiting for aplay
        f_getpipe_sz = getattr(fcntl, "F_GETPIPE_SZ", 1032)
        assert fcntl.fcntl(read_fd, f_getpipe_sz) <= 4 * FRAME_SAMPLES * 2 * 2
        frames = [array.array("h", [1000 + i] * FRAME_SAMPLES).tobytes() for i in range(3)]
        for f in frames:
            spk._ros.subscriptions["/remote_control/mic"](AUDIO_FORMAT, f)
        time.sleep(0.2)
        info = spk.dispatch("info", {})
        assert info["queue_ms"] == 3 * FRAME_MS and info["pipe_ms"] <= FRAME_MS
        os.read(read_fd, 1 << 20)  # aplay reads: the next frame follows
        assert wait_for(lambda: spk.dispatch("info", {})["queue_ms"] == 2 * FRAME_MS)
    finally:
        _release(spk, reads)


def test_speaker_offers_no_run_time_latency_action():
    spk, _ = _pipe_speaker()
    params = spk.get_tools()[0]["inputSchema"]["x-action-params"]
    assert set(params) == {"start", "stop", "info", "get_volume", "set_volume"}
    assert spk.dispatch("set_latency", {"live_queue_ms": 96}) is None


def test_aplay_stderr_is_drained_and_underruns_are_counted():
    # aplay prints every underrun on stderr; never read, that pipe fills and aplay blocks.
    import os
    spk, reads = _pipe_speaker(stderr=b"underrun!!! (at least 1.234 ms long)\n" * 3)
    info = spk.dispatch("start", {"input_topic": "/a"})
    try:
        assert "max_wake_late_ms" in info
        assert wait_for(lambda: spk.dispatch("info", {})["underruns"] == 3)
    finally:
        _release(spk, reads)


def test_live_mode_skips_a_pause_in_front_of_newer_audio():
    # Speech that starts in the middle of a 256 ms browser burst used to wait behind the silence
    # sent before it. In live mode that silence is skipped; the speech and its own pauses with
    # nothing behind them still play.
    now = [0.0]
    stdin = RecordingStdin(gated=True)
    spk, ros, _ = speaker_with(stdin, clock=lambda: now[0])
    spk.dispatch("start", {"input_topic": "/remote_control/mic"})
    assert wait_for(lambda: stdin.entered == 1)  # keep-alive frame blocked in write
    cb = ros.subscriptions["/remote_control/mic"]
    burst = [_frame(5), _frame(-7), _frame(9), _frame(3), _frame(6000), _frame(7000), _frame(-5000), _frame(4)]
    for f in burst:
        cb(AUDIO_FORMAT, f)
    for _ in range(12):
        stdin.gate.release()
    assert wait_for(lambda: len(stdin.writes) >= 5)
    played = [array.array("h", w)[0] for w in stdin.writes[1:5]]
    assert played == [6000, 7000, -5000, 4]  # the trailing pause plays: nothing waits behind it
    assert spk.dispatch("info", {})["skipped_quiet"] == 4
    for _ in range(40):
        stdin.gate.release()
    spk.dispatch("stop", {})
    # TTS (not live) plays its pauses.
    stdin = RecordingStdin()
    spk, ros, _ = speaker_with(stdin)
    spk.dispatch("start", {"input_topic": "/tts"})
    for f in burst:
        ros.subscriptions["/tts"](AUDIO_FORMAT, f)
    assert wait_for(lambda: sum(1 for w in stdin.writes if any(w)) == 8)
    assert spk.dispatch("info", {})["skipped_quiet"] == 0
    spk.dispatch("stop", {})


def test_keep_alive_warms_the_amplifier_up_before_the_first_audio():
    # The amplifier switches on only after the new PCM has run for up to ~0.1 s plus its own
    # start-up; TTS that played at once lost its first syllable ("我爱第四范式" -> "爱第四范式").
    # A freshly started aplay gets speaker_preroll_ms of silence first; the audio waits, unlost.
    stdin = RecordingStdin()
    processes = []

    def popen(cmd, **kwargs):
        processes.append(FakePlayback())
        processes[-1].stdin = stdin
        return processes[-1]
    ros = FakeRos()
    spk = HeliosSpeaker({"speaker_preroll_ms": 300}, ros=ros, popen=popen, mixer=FakeMixer())
    started = time.monotonic()
    spk.dispatch("start", {"input_topic": "/tts"})
    word = b"\x10\x27" * FRAME_SAMPLES  # 10000
    ros.subscriptions["/tts"](AUDIO_FORMAT, word)
    assert wait_for(lambda: any(any(w) for w in stdin.writes))
    first_audio = time.monotonic() - started
    silent = [w for w in stdin.writes[:stdin.writes.index(next(w for w in stdin.writes if any(w)))]]
    assert first_audio >= 0.29 and len(silent) >= 8  # ~300 ms of 32 ms silence frames first
    assert spk.dispatch("info", {})["dropped"] == 0
    spk.dispatch("stop", {})


def test_speaker_rejects_an_oversized_audio_message_before_splitting_it():
    # A malformed or hostile publisher can send a huge AudioChunk; splitting it frame by frame
    # on the ROS executor thread would hold up stop/start and other callbacks. It is rejected
    # whole, like the S10 card's MAX_AUDIO_FRAME_BYTES, and the queue is left untouched.
    from rokae.helios.audio import MAX_AUDIO_CHUNK_BYTES
    spk, ros, processes = speaker(FakeMixer())
    spk.dispatch("start", {"input_topic": "/tts"})
    spk._writer = None  # freeze the writer so the queue is not drained
    callback = ros.subscriptions["/tts"]
    split = []
    spk._enqueue = lambda q, frame: split.append(len(frame))
    callback(AUDIO_FORMAT, b"\x01\x00" * (MAX_AUDIO_CHUNK_BYTES // 2 + 1))
    assert split == []
    info = spk.dispatch("info", {})
    assert info["rejected"] == 1 and "rejected" in info["last_error"]
    assert info["queue_ms"] == 0
    # A normal 2 s TTS chunk at the limit's side still plays.
    callback(AUDIO_FORMAT, b"\x01\x00" * 16000 * 2)
    assert len(split) == 2 * 1000 // 32  # whole frames; the 16 ms tail waits for the next chunk
    spk.dispatch("stop", {})


def test_tts_arriving_during_the_warm_up_keeps_its_first_frames():
    # Core starts the speaker together with TTS: a 160 ms prebuffer, then real time. During the
    # 300 ms warm-up that is more than the 400 ms queue; the oldest frames, the start of the
    # first word, were dropped ("我" heard cut in half). Nothing may be dropped now.
    stdin = RecordingStdin()

    def popen(cmd, **kwargs):
        process = FakePlayback()
        process.stdin = stdin
        return process
    ros = FakeRos()
    spk = HeliosSpeaker({"speaker_preroll_ms": 300}, ros=ros, popen=popen, mixer=FakeMixer())
    spk.dispatch("start", {"input_topic": "/tts"})
    callback = ros.subscriptions["/tts"]
    frames = [array.array("h", [1000 + i] * FRAME_SAMPLES).tobytes() for i in range(30)]
    for frame in frames[:5]:  # TTS prebuffer
        callback(AUDIO_FORMAT, frame)
    for frame in frames[5:]:  # then real time
        time.sleep(FRAME_MS / 1000)
        callback(AUDIO_FORMAT, frame)
    assert spk.dispatch("info", {})["dropped"] == 0
    audio = [w for w in stdin.writes if any(w)]
    assert wait_for(lambda: any(w for w in stdin.writes if any(w)))
    first = array.array("h"); first.frombytes(next(w for w in stdin.writes if any(w))[:4])
    assert first[0] == 1000  # the very first frame of the word is the first audio played
    spk.dispatch("stop", {})


def test_tts_prebuffer_and_catch_up_bursts_are_played_whole():
    # Perception TTS sends a 500 ms prebuffer (5 x 100 ms) at once and, when synthesis falls
    # behind, catches up in bursts of up to 2 s. A 400 ms queue dropped the oldest frames, the
    # start of the utterance ("我爱第四范式" lost its "我"); TTS is not trimmed either.
    spk, ros, stdin, now = None, None, RecordingStdin(gated=True), [0.0]
    spk, ros, _ = speaker_with(stdin, clock=lambda: now[0])
    spk.dispatch("start", {"input_topic": "/perception/tts"})
    assert wait_for(lambda: stdin.entered == 1)
    callback = ros.subscriptions["/perception/tts"]
    tts_frame = 3200  # 100 ms
    sent = 0
    for _ in range(5 + 20):  # prebuffer, then a 2 s catch-up burst, all before playback moves
        callback(AUDIO_FORMAT, array.array("h", [1000 + sent] * (tts_frame // 2)).tobytes())
        sent += 1
    t = 0.0
    for _ in range(40):  # 1.3 s of playback with that backlog standing
        t += FRAME_MS / 1000
        _write_one(spk, stdin, now, t)
    info = spk.dispatch("info", {})
    assert info["dropped"] == 0 and info["trimmed"] == 0
    played = [array.array("h", w)[0] for w in stdin.writes if any(w)]
    assert played[0] == 1000  # the utterance starts at its first frame
    for _ in range(200):
        stdin.gate.release()
    spk.dispatch("stop", {})


def test_tts_chunks_fill_whole_frames_and_the_last_bit_still_plays():
    # 100 ms TTS chunks are not a whole number of 32 ms frames. The remainder joins the next
    # chunk instead of taking a queue slot of its own; the very end plays once nothing follows.
    stdin = RecordingStdin()
    spk, ros, _ = speaker_with(stdin)
    spk.dispatch("start", {"input_topic": "/perception/tts"})
    try:
        # Use the shutdown sentinel to stop the consumer while keeping the subscription active.
        spk._queue.put_nowait(None)
        spk._writer.join(timeout=2)
        assert not spk._writer.is_alive(), "Playback writer must exit before checking the queue"
        callback = ros.subscriptions["/perception/tts"]
        for i in range(10):  # 1 s of TTS
            callback(AUDIO_FORMAT, array.array("h", [1000 + i] * 1600).tobytes())
        assert spk._queue.qsize() == 31
        assert len(spk._partial) == 16000 * 2 - 31 * FRAME_SAMPLES * 2
    finally:
        spk.dispatch("stop", {})

    # The writer flushes the tail when the queue runs dry.
    stdin = RecordingStdin()
    spk, ros, _ = speaker_with(stdin)
    spk.dispatch("start", {"input_topic": "/perception/tts"})
    try:
        ros.subscriptions["/perception/tts"](AUDIO_FORMAT, array.array("h", [777] * 1600).tobytes())
        assert wait_for(lambda: sum(1 for w in stdin.writes if any(w)) == 4)
        lengths = [len(w) for w in stdin.writes if any(w)]
        assert lengths == [2048, 2048, 2048, 256]  # 3 whole stereo frames, then the 4 ms tail
    finally:
        spk.dispatch("stop", {})
