"""Exercise the Pro card wiring with one synthetic ALSA stream and a fake ROS bridge."""

import json
import sys
import threading
import time
from types import SimpleNamespace

import pytest
import test_s10_sound_direction as shared
from common.vendor_runtime import DriverBundle
from deep_robotics.s10_pro import direction_card
from deep_robotics.s10_pro import sound_direction as doa
from test_s10_sound_sectors import EPOCH, PROFILE, recording

audio = shared.audio  # Reuse the offline ROS message fixture.


@pytest.mark.parametrize("spatial", [False, True])
def test_pro_sector_card_shares_the_mic_capture_and_clock(audio, tmp_path, monkeypatch, spatial):
    from deep_robotics.s10_pro import device

    path = tmp_path / "sectors.json"
    path.write_text(json.dumps({**PROFILE, "spatial_whitening": spatial}), encoding="utf-8")
    cfg = {"model_variant": "pro",
           "audio": {"capture_device": PROFILE["device"], "capture_channels": 6, "capture_channel": 1},
           "sound_direction": {"calibration_path": str(path)}}
    monkeypatch.setitem(sys.modules, "audio", audio)
    monkeypatch.setattr(audio, "_is_local_address", lambda _: True)
    for name in ("BasicServerClient", "S10ControlledSpatialPlugin", "FrontDepthPlugin"):
        monkeypatch.setattr(device, name, lambda *_: None)
    plugins = device.build_plugins(cfg, "test")
    mic = next(p for p in plugins if isinstance(p, audio.S10MicPlugin))
    card = next(p for p in plugins if isinstance(p, direction_card.S10SoundDirectionPlugin))
    assert card.mic is mic
    bridge = shared.Bridge()
    mic.nodes = SimpleNamespace(bridge=bridge)
    bundle = DriverBundle([mic, card])

    # Twelve background blocks and two six-block votes, ending on the first event.
    pcm = recording(PROFILE["templates"]["left"], active=12)
    frames = iter(pcm.reshape(-1, doa.FRAME, 6))
    released = threading.Event()
    ready = threading.Semaphore(1)
    receive = mic.array_frames.get
    calls = []

    def take_frame(**kwargs):
        item = receive(**kwargs)
        ready.release()
        return item

    def read(size):
        frame = next(frames, None)
        if frame is None:
            released.wait(timeout=5)
            return b""
        if not ready.acquire(timeout=4):
            raise OSError("direction worker stopped consuming frames")
        clock.us += doa.FRAME_US
        return frame.tobytes()

    def popen(cmd, **kwargs):
        calls.append(cmd)
        pipe = SimpleNamespace(read=read, close=lambda: None)
        return SimpleNamespace(stdout=pipe, stderr=None, poll=lambda: None,
                               terminate=released.set, wait=lambda timeout: None)

    clock = SimpleNamespace(us=EPOCH, time_ns=lambda: clock.us * 1000,
                            monotonic=time.monotonic, sleep=time.sleep)
    monkeypatch.setattr(audio, "time", clock)
    monkeypatch.setattr(direction_card, "time", clock)
    monkeypatch.setattr(mic.array_frames, "get", take_frame)
    monkeypatch.setattr(audio, "shutil", SimpleNamespace(which=lambda _: "arecord"))
    monkeypatch.setattr(audio, "subprocess", SimpleNamespace(Popen=popen, PIPE=-1))
    try:
        bundle.start_all()
        assert bridge.fresh.wait(timeout=4), bridge.messages
        command, = calls
        assert command[0] == "arecord"
        assert command[command.index("-D") + 1] == PROFILE["device"]
        assert command[command.index("-c") + 1] == "6"
        assert all(msg.format == "audio/pcm-16k" for msg in bridge.audio)
        assert b"".join(msg.data for msg in bridge.audio) == pcm[:, 1].tobytes()
        stamps = [msg.header.stamp for msg in bridge.audio]
        starts = [s.sec * 1_000_000 + s.nanosec // 1000 for s in stamps]
        assert starts == [EPOCH + i * doa.FRAME_US for i in range(48)]
        info = bundle.dispatch("sound_direction", {"action": "info"})
        assert info["state"] == "running"
        assert info["calibrated_directions"] == ["front", "right", "back", "left"]
        event = info["sound_direction"]
        assert event == bridge.messages[-1]
        assert (event["state"], event["direction_mode"], event["sector"]) == ("fresh", "four_sectors", "left")
        assert event["angle_deg"] == 90
        assert event["angle_convention"] == "robot_front_0_left_positive_ccw"
        assert event["audio_window_start_us"] == starts[24]
        assert event["audio_window_end_us"] == starts[-1] + doa.FRAME_US
        bundle.dispatch("sound_direction", {"action": "stop"})
        assert bundle.dispatch("mic", {"action": "info"})["state"] == "running"
        assert not released.is_set()
    finally:
        bundle.stop_all()
