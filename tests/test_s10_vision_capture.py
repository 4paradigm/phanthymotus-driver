"""Offline tests for the S10 Pro vision_capture card (photos + 10 s video).

No ROS, no robot: ``S10Nodes`` is replaced by a fake that keeps the same
surface the card uses (``front_camera_frame``, ``acquire_camera`` /
``release_camera`` / ``camera_active``, ``camera_undistortion`` and a real
``CoreBridge`` tap table). Recording tests drive the taps from a thread and
encode with the ffmpeg on PATH; they skip when ffmpeg or libx264 is missing.

Run: python3 -m pytest tests/test_s10_vision_capture.py -q
"""
from __future__ import annotations

import importlib
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "s10_pro"
sys.path.insert(0, str(ROOT))

from common import snapshot_archive as sa  # noqa: E402
from common.ffmpeg import ffmpeg_executable  # noqa: E402
from deep_robotics.s10_pro import av_recording as recording  # noqa: E402
from deep_robotics.s10_pro import media_collect  # noqa: E402
from deep_robotics.s10_pro.domain_bridge import CoreBridge  # noqa: E402
from deep_robotics.s10_pro.vision_capture import (  # noqa: E402
    ACTIONS, PROPERTIES, LANE, OWNER, S10VisionCapturePlugin)


def _ours(owner):
    return owner.startswith(OWNER + ":")


def _jpeg(width=640, height=360, fill=b"\x00" * 32):
    """Smallest byte string the card treats as a JPEG with a size header."""
    sof = b"\xff\xc0" + struct.pack(">HBHHB", 11, 8, height, width, 1) + b"\x01\x11\x00"
    return b"\xff\xd8" + sof + fill + b"\xff\xd9"


def _real_jpeg(index, width=64, height=36):
    """A decodable JPEG from ffmpeg, so the encoder sees real frames."""
    colour = "0x%02x%02x%02x" % ((index * 40) % 256, 80, 160)
    out = subprocess.run(
        [ffmpeg_executable(), "-loglevel", "error", "-f", "lavfi", "-i",
         f"color=c={colour}:s={width}x{height}:d=0.04", "-frames:v", "1",
         "-f", "image2pipe", "-vcodec", "mjpeg", "-"],
        check=True, capture_output=True)
    return out.stdout


def _have_encoders():
    # Same lookup the recorder and the Dockerfile gate use, so a machine with
    # only the imageio-ffmpeg wheel and no PATH ffmpeg still runs these.
    executable = ffmpeg_executable()
    if not executable:
        return False
    out = subprocess.run([executable, "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
    return " libx264 " in out and " aac " in out


needs_ffmpeg = pytest.mark.skipif(
    not _have_encoders(), reason="no ffmpeg with libx264/aac for the recorder (imageio-ffmpeg or PATH)")


class FakeUndistortion:
    def __init__(self):
        self.value = 0

    def generation(self, _lane):
        return self.value


class FakeNodes:
    """The slice of S10Nodes the card touches."""

    def __init__(self, clock=time.monotonic):
        self.bridge = CoreBridge.__new__(CoreBridge)
        self.bridge._taps = {}
        self.bridge._taps_lock = threading.Lock()
        self.bridge._tap_failures = {}
        self.camera_undistortion = FakeUndistortion()
        self.owners = set()
        self.events = []
        self.pull_stops = 0
        self.frame = None
        self.clock = clock

    def front_camera_frame(self):
        return self.frame

    def set_frame(self, data, age=0.0):
        self.frame = (self.camera_undistortion.value, self.clock() - age, data)

    # Same semantics as S10Nodes: owners are a set per lane, and the RTSP pull
    # stops (and the cached front frame is dropped) once the set is empty.
    def acquire_camera(self, lane, owner="card"):
        self.events.append(("acquire", lane, owner))
        self.owners.add((lane, owner))
        return True

    def release_camera(self, lane, owner="card"):
        self.events.append(("release", lane, owner))
        if (lane, owner) not in self.owners:
            return False
        self.owners.discard((lane, owner))
        if not self.camera_active(lane):
            self.pull_stops += 1
        return True

    def camera_active(self, lane):
        return any(item[0] == lane for item in self.owners)

    def publish(self, lane, data, stamp_ns=None, fmt=None):
        stamp_ns = time.time_ns() if stamp_ns is None else stamp_ns
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)),
            data=data)
        if fmt is not None:
            # audio.py sets ``format`` on the mic messages it publishes.
            message.format = fmt
        self.bridge._run_taps(lane, message)


def _plugin(tmp_path, nodes, **settings):
    config = {"vision_capture": {"output_dir": str(tmp_path / "archive"), **settings}}
    notified = []
    slot = sa.RecordingSlot("vision_capture", failure_code="AV_RECORD_FAILED",
                            notify=lambda *event: notified.append(event),
                            response_timeout_s=0.2)
    plugin = S10VisionCapturePlugin(config, nodes, recorder=slot)
    return plugin, notified


def _wait(predicate, timeout=20.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


# -- contract ---------------------------------------------------------------------

def test_tool_schema_and_dispatch_come_from_one_table(tmp_path):
    plugin, _ = _plugin(tmp_path, FakeNodes())
    tool = plugin.get_tool()
    schema = tool["inputSchema"]
    assert tool["name"] == "vision_capture" and tool["type"] == "actuator"
    assert schema["properties"]["action"]["enum"] == list(ACTIONS)
    assert set(schema["x-action-params"]) == set(ACTIONS)
    assert schema["x-completion"] == {"actions": ["record_video"], "timeout": 55}
    for spec in schema["x-action-params"].values():
        assert set(spec["params"]) <= set(schema["properties"])
    assert plugin.dispatch("start", {}) == {"ok": True, "state": "ready"}


def _a3_contract():
    """ACTIONS and PROPERTIES of the A3 card, read as literals (no ROS import)."""
    import ast
    tree = ast.parse((ROOT / "agibot" / "A3" / "vision_capture.py").read_text())
    tables = {}
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id in ("ACTIONS", "PROPERTIES")):
            if node.targets[0].id == "PROPERTIES":
                # "action" carries a computed enum; the rest are literals.
                node.value.keys, node.value.values = zip(*[
                    (k, v) for k, v in zip(node.value.keys, node.value.values)
                    if k.value != "action"])
            tables[node.targets[0].id] = ast.literal_eval(node.value)
    return tables["ACTIONS"], tables["PROPERTIES"]


def test_action_contract_matches_the_a3_card():
    """A skill calls every robot's vision_capture the same way."""
    a3_actions, a3_properties = _a3_contract()
    assert list(ACTIONS) == list(a3_actions)
    for action, spec in ACTIONS.items():
        assert spec["params"] == a3_actions[action]["params"], action
        assert spec["handler"] == a3_actions[action]["handler"], action
    for name, schema in PROPERTIES.items():
        if name == "action":
            continue
        a3 = a3_properties[name]
        assert (schema["type"], schema.get("default"), schema.get("deprecated")) == \
            (a3["type"], a3.get("default"), a3.get("deprecated")), name


def test_dispatch_rejects_unknown_actions_and_arguments(tmp_path):
    plugin, _ = _plugin(tmp_path, FakeNodes())
    assert plugin.dispatch("teleport", {})["code"] == "UNKNOWN_ACTION"
    assert plugin.dispatch("list", {"name": "x.jpg"})["code"] == "INVALID_ARGUMENT"
    assert plugin.dispatch("capture_photo", {"image_name": 7})["code"] == "INVALID_ARGUMENT"
    assert plugin.dispatch("record_video", {"include_audio": "yes"})["code"] == "INVALID_AUDIO_OPTION"
    # The bundle and Core inject these; they are not user arguments.
    assert plugin.dispatch("list", {"_tool_name": "vision_capture", "instance_id": "a"})["ok"]


def _foreign_domain_bridge():
    """Another driver's ``domain_bridge`` that is already imported in this process, or None.

    A3 ships a ``domain_bridge.py`` of its own. Its tests import it under that
    name before the S10 tests run in the same process, and S10's driver entry
    then gets A3's module and fails on a name it does not have.
    """
    loaded = sys.modules.get("domain_bridge")
    if loaded is None or not getattr(loaded, "__file__", None):
        return None
    if Path(loaded.__file__).resolve().is_relative_to(DRIVER):
        return None
    return loaded.__file__


def test_card_is_off_by_default_and_registers_when_enabled(monkeypatch):
    monkeypatch.syspath_prepend(str(DRIVER))
    import importlib.util
    import tempfile
    monkeypatch.setenv("S10_CAMERA_UNDISTORT_CONFIG", str(Path(tempfile.mkdtemp()) / "u.json"))
    spec = importlib.util.spec_from_file_location("s10_device_for_vc_test", DRIVER / "device.py")
    device = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(device)
    except ImportError as exc:
        # Each driver image runs the whole tests/ directory. A3 has its own
        # domain_bridge.py, and A3's tests have already imported it under that
        # name in the same process, so S10's driver entry cannot be loaded there.
        # This test needs the S10 driver; the S10 image runs it.
        foreign = _foreign_domain_bridge()
        if foreign is not None:
            pytest.skip(f"S10 driver entry does not load in this image: {exc} ({foreign} is imported as domain_bridge)")
        raise

    class Native:
        def __init__(self, *_args, **_kwargs):
            pass

    monkeypatch.setattr(device, "BasicServerClient", Native)
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    def names_of(plugins):
        return [tool["name"] for p in plugins
                for tool in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]

    # Off by default until measured on the robot, and (like other default-off
    # cards) not listed in driver.yaml, so the canvas never shows a card that
    # is not registered.
    assert config["vision_capture"]["enabled"] is False
    assert "vision_capture" not in names_of(device.build_plugins(config))
    cards = {card["name"] for card in yaml.safe_load((DRIVER / "driver.yaml").read_text())["cards"]}
    assert "vision_capture" not in cards

    config["vision_capture"]["enabled"] = True
    assert names_of(device.build_plugins(config)).count("vision_capture") == 1

    # The code default fails closed too: an older or hand-kept config with no
    # vision_capture block must not register the card.
    del config["vision_capture"]
    assert "vision_capture" not in names_of(device.build_plugins(config))


def test_dockerfile_installs_the_encoders():
    # Module copies are checked by tests/test_dockerfile_copies.py (import graph);
    # this pins the encoder check to the binary the recorder actually resolves.
    lines = (DRIVER / "Dockerfile").read_text().splitlines()
    gate = [line for line in lines if line.startswith("RUN") and "-encoders" in line]
    assert len(gate) == 1
    assert "ffmpeg_executable" in gate[0] and "' libx264 '" in gate[0] and "' aac '" in gate[0]
    # The gate must name a missing ffmpeg instead of a TypeError on None.
    assert "assert exe" in gate[0]


def test_a_broken_recorder_import_reports_the_reason(tmp_path, monkeypatch):
    """A real ImportError reaches the skill with its text.

    The recorder module imports media_collect through the package, so a
    broken install raises inside the import; discarding the reason would
    surface as a bare "module unavailable" after admission.
    """
    plugin, _ = _plugin(tmp_path, FakeNodes())
    real_import = importlib.import_module

    def broken(name, *args, **kwargs):
        if name == "deep_robotics.s10_pro.av_recording":
            raise ImportError("No module named 'deep_robotics.s10_pro.media_collect'")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr("deep_robotics.s10_pro.vision_capture.importlib.import_module", broken)
    with pytest.raises(RuntimeError, match="media_collect"):
        plugin._record_av(SimpleNamespace())


# -- bridge taps -------------------------------------------------------------------

def test_bridge_tap_sees_messages_before_the_dds_queue_and_survives_errors():
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}
    bridge._processes = {}
    bridge._queues = {}
    bridge._errors = {}
    bridge._last_error = {}
    seen = []

    def broken(_message):
        raise RuntimeError("boom")

    bridge.add_tap("camera_front", broken)
    bridge.add_tap("camera_front", seen.append)
    # The DDS half fails (no lane process in this test); the taps still ran.
    bridge.publish("camera_front", "/t", SimpleNamespace(__name__="CompressedImage"),
                   lambda m: b"", "frame-1")
    assert seen == ["frame-1"]
    bridge.remove_tap("camera_front", broken)
    bridge.remove_tap("camera_front", seen.append)
    assert bridge._taps == {}


def test_a_failed_camera_release_is_retried_by_the_next_stop():
    """A release that raises keeps the hold, so the recorder's cleanup retries it."""
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}
    calls = []

    def release():
        calls.append("release")
        if len(calls) == 1:
            raise RuntimeError("busy")

    source = recording.BridgeInput(bridge, "camera_front", "mic_audio",
                                   acquire_camera=lambda: True, release_camera=release)
    source.start(lambda *item: None)
    with pytest.raises(RuntimeError):
        source.stop()
    assert bridge._taps == {}
    source.stop()                       # the retry releases the camera
    source.stop()                       # and nothing is released twice
    assert calls == ["release", "release"]


def test_a_failed_start_reports_its_own_error_not_the_cleanup_one():
    """When a tap cannot be added and the camera release then fails too, the
    caller sees why the start failed."""
    class Bridge:
        def __init__(self):
            self.added = []

        def add_tap(self, lane, callback):
            if lane == "mic_audio":
                raise ValueError("no mic lane")
            self.added.append(lane)

        def remove_tap(self, lane, callback):
            self.added.remove(lane)

    def release():
        raise RuntimeError("release failed")

    bridge = Bridge()
    source = recording.BridgeInput(bridge, "camera_front", "mic_audio",
                                   acquire_camera=lambda: True, release_camera=release)
    with pytest.raises(ValueError, match="no mic lane"):
        source.start(lambda *item: None)
    assert bridge.added == []


def test_the_result_says_audio_was_requested_when_the_mic_is_off(tmp_path, monkeypatch):
    """include_audio is the track; audio_requested is what the caller asked for."""
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    monkeypatch.setattr(recording, "record_av", lambda host, session, collect_audio, audio_meta: {
        "ok": True, "include_audio": collect_audio, **audio_meta})
    admitted = plugin.dispatch("record_video", {"include_audio": True})
    plugin.response_sent(admitted["action_id"])
    assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    assert result["include_audio"] is False and result["audio_requested"] is True
    assert result["audio_state"] == "mic_not_capturing"


def test_the_input_source_ignores_mic_messages_of_another_format():
    """The recorder muxes mono 16 kHz PCM, so that is the only mic format it takes.

    audio.py is the only publisher on the mic lane and always sets the format.
    A message of another format, or without one, is dropped at the input source;
    in the buffer it would end the take as invalid audio.
    """
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}
    got = []
    source = recording.BridgeInput(bridge, "camera_front", "mic_audio")
    source.start(lambda kind, stamp, data: got.append((kind, data)))

    def mic(fmt):
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=0)), data=b"\x01\x00" * 16)
        if fmt is not None:
            message.format = fmt
        bridge._run_taps("mic_audio", message)

    mic("audio/pcm-16k")
    mic("audio/opus")
    mic(None)
    source.stop()
    assert got == [("audio", b"\x01\x00" * 16)]
    assert bridge._taps == {}


def test_the_mic_probe_ignores_messages_of_another_format(tmp_path):
    """The probe judges only bytes the recorder would keep.

    The recorder's input source drops anything that is not audio.py's PCM
    format. The probe reads its payload as s16le, so without the same
    filter a second publisher on the lane would be reported as ok here and
    the take would then come out with a silent track.
    """
    plugin, _ = _plugin(tmp_path, FakeNodes(), mic_window_s=0.02)

    class ProbeBridge:
        def add_tap(self, lane, callback):
            callback(SimpleNamespace(data=b"\x7f\x7f" * 8, format="audio/opus"))

        def remove_tap(self, lane, callback):
            pass

    result = plugin._probe_mic(ProbeBridge())
    assert result["audio_state"] == "mic_not_capturing"
    assert result["audio_rms_db"] is None and result["audio_peak_db"] is None


# -- photos ------------------------------------------------------------------------

def test_capture_photo_saves_the_fresh_front_frame(tmp_path):
    nodes = FakeNodes()
    nodes.set_frame(_jpeg(), age=0.1)
    plugin, _ = _plugin(tmp_path, nodes)
    result = plugin.dispatch("capture_photo", {"image_name": "gauge_1"})
    assert result["ok"] and result["state"] == "captured"
    path = Path(result["file_path"])
    assert path == tmp_path / "archive" / "photos" / "gauge_1.jpg"
    assert path.read_bytes() == _jpeg()
    assert (result["image_width"], result["image_height"]) == (640, 360)
    assert result["camera"] == "camera_front"
    (kind1, lane1, owner1), (kind2, lane2, owner2) = nodes.events
    assert (kind1, lane1, kind2, lane2) == ("acquire", LANE, "release", LANE)
    assert owner1 == owner2 and _ours(owner1)
    assert plugin.dispatch("capture_photo", {"image_name": "gauge_1"})["code"] == "FILE_EXISTS"


def test_capture_photo_waits_for_a_cold_stream(tmp_path):
    nodes = FakeNodes()
    plugin, _ = _plugin(tmp_path, nodes, frame_wait_s=2.0)
    threading.Timer(0.2, lambda: nodes.set_frame(_jpeg())).start()
    result = plugin.dispatch("capture_photo", {})
    assert result["ok"], result
    assert Path(result["filename"]).name.startswith("front_")


def test_capture_photo_refuses_stale_or_wrong_generation_frames(tmp_path):
    nodes = FakeNodes()
    plugin, _ = _plugin(tmp_path, nodes, frame_wait_s=0.2, max_frame_age_s=1.0)
    nodes.set_frame(_jpeg(), age=5.0)
    stale = plugin.dispatch("capture_photo", {})
    assert stale["code"] == "CAMERA_UNAVAILABLE"
    nodes.set_frame(_jpeg())
    nodes.camera_undistortion.value = 1  # undistort toggled after this frame
    assert plugin.dispatch("capture_photo", {})["code"] == "CAMERA_UNAVAILABLE"
    assert not nodes.owners  # the lane is released even when the capture fails


def test_capture_photo_without_ros_runtime_is_a_structured_error(tmp_path):
    plugin, _ = _plugin(tmp_path, None)
    assert plugin.dispatch("capture_photo", {})["code"] == "CAMERA_UNAVAILABLE"
    assert plugin.dispatch("record_video", {})["code"] == "CAMERA_UNAVAILABLE"
    assert plugin.dispatch("info", {})["ok"]


def test_capture_photo_fails_fast_when_the_front_stream_is_unconfigured(tmp_path):
    """acquire_camera returning False is a config error, not a slow stream."""
    nodes = FakeNodes()
    nodes.acquire_camera = lambda lane, owner="card": False
    nodes.set_frame(_jpeg())  # even a cached frame must not be used
    plugin, _ = _plugin(tmp_path, nodes, frame_wait_s=5.0)
    started = time.monotonic()
    result = plugin.dispatch("capture_photo", {})
    assert time.monotonic() - started < 1.0  # did not sit out frame_wait_s
    assert result["code"] == "CAMERA_UNAVAILABLE"
    assert "RTSP" in result["message"] and "camera_front" in result["message"]
    assert not nodes.owners and nodes.events == []
    assert plugin.dispatch("info", {})["last_capture"]["status"] == "error"


def test_photo_dimensions_come_from_the_saved_frame(tmp_path, monkeypatch):
    """A concurrent capture must not change the size reported for this file."""
    nodes = FakeNodes()
    small, big = _jpeg(320, 180), _jpeg(640, 360)
    nodes.set_frame(small)
    plugin, _ = _plugin(tmp_path, nodes)
    original = sa.save_photo

    def racing_save(source, output_dir, image_name=None, **kwargs):
        result = original(source, output_dir, image_name, **kwargs)
        if image_name == "first":
            # Another photo finishes between this save and its reply.
            nodes.set_frame(big)
            plugin.dispatch("capture_photo", {"image_name": "second"})
        return result

    monkeypatch.setattr(sa, "save_photo", racing_save)
    first = plugin.dispatch("capture_photo", {"image_name": "first"})
    assert first["ok"], first
    assert (first["image_width"], first["image_height"]) == (320, 180)
    assert Path(first["file_path"]).read_bytes() == small


def test_list_delete_and_info(tmp_path):
    nodes = FakeNodes()
    nodes.set_frame(_jpeg())
    plugin, _ = _plugin(tmp_path, nodes)
    plugin.dispatch("capture_photo", {"image_name": "a"})
    listed = plugin.dispatch("list", {})
    assert [item["filename"] for item in listed["files"]] == ["a.jpg"]
    info = plugin.dispatch("info", {})
    assert info["camera"] == "camera_front" and info["frame_fresh"] is True
    assert info["last_capture"]["status"] == "captured"
    assert plugin.dispatch("delete", {"name": "a.jpg"})["ok"]
    assert plugin.dispatch("list", {})["files"] == []


# -- audio placement -------------------------------------------------------------------

class _Wav:
    def __init__(self):
        self.data = bytearray()

    def setparams(self, _params):
        pass

    def writeframesraw(self, data):
        self.data.extend(data)


def test_sample_clock_keeps_bunched_arrivals_and_pads_real_gaps():
    wav = _Wav()
    origin = 1_000_000_000_000
    timeline = media_collect.AudioTimeline(wav, origin, 2)
    assembler = media_collect.SampleClockAssembler(timeline)
    chunk = struct.pack("<512h", *([1000] * 512))  # 32 ms
    # audio.py stamps the first sample. Ten chunks arrive in two bunches of
    # five (SSH jitter), starting exactly at the window origin: nothing lost.
    for index in range(10):
        bunch_first = origin + (0 if index < 5 else 5) * 32_000_000
        assembler.add(bunch_first + index, chunk)
    assert timeline.received == 10 * 512 and timeline.trimmed == 0
    assert timeline.padded == 0  # the first chunk lands at the origin, not 32 ms early
    # Then 400 ms of samples never arrive: the clock re-anchors, the gap pads.
    assembler.add(origin + 10 * 32_000_000 + 400_000_000, chunk)
    info = assembler.finish()
    assert info["audio_reanchors"] == 1
    assert info["audio_state"] == "interrupted"
    assert len(wav.data) == 2 * 16000 * 2


# -- recording -------------------------------------------------------------------------

class _Feeder:
    """Publish front frames at 15 fps and, optionally, mic PCM every 32 ms."""

    def __init__(self, nodes, *, audio=True, frames=None, stop_video_after_s=None,
                 silent=False, audio_stops_after_s=None):
        self.nodes = nodes
        self.audio = audio
        self.silent = silent
        self.audio_stops_after_s = audio_stops_after_s
        self.frames = frames or [_jpeg()]
        self.stop_video_after_s = stop_video_after_s
        self.stop = threading.Event()
        self.threads = []

    def __enter__(self):
        self.threads = [threading.Thread(target=self._video, daemon=True)]
        if self.audio:
            self.threads.append(threading.Thread(target=self._audio, daemon=True))
        for thread in self.threads:
            thread.start()
        return self

    def __exit__(self, *_exc):
        self.stop.set()
        for thread in self.threads:
            thread.join(1)

    def _video(self):
        # Like the real lane: frames flow only while someone holds the pull,
        # and each published frame also refreshes front_camera_frame().
        start = time.monotonic()
        index = 0
        while not self.stop.wait(1 / 15):
            if self.stop_video_after_s and time.monotonic() - start > self.stop_video_after_s:
                continue
            if not self.nodes.camera_active("camera_front"):
                continue
            frame = self.frames[index % len(self.frames)]
            self.nodes.set_frame(frame)
            self.nodes.publish("camera_front", frame)
            index += 1

    def _audio(self):
        # Schedule on absolute time like a sound card: wait(0.032) alone
        # oversleeps and would starve the take of samples.
        tone = struct.pack("<512h", *([800, -800] * 256))
        if self.silent:
            tone = bytes(len(tone))
        start = time.monotonic()
        sent = 0
        while not self.stop.is_set():
            if self.audio_stops_after_s and time.monotonic() - start > self.audio_stops_after_s:
                return
            due = start + (sent + 1) * 0.032
            delay = due - time.monotonic()
            if delay > 0 and self.stop.wait(delay):
                return
            # Stamp like audio.py: arrival minus one frame (first-sample time).
            self.nodes.publish("mic_audio", tone, stamp_ns=time.time_ns() - 32_000_000,
                              fmt="audio/pcm-16k")
            sent += 1


def _short(monkeypatch, seconds=2):
    monkeypatch.setattr("deep_robotics.s10_pro.vision_capture.DEFAULT_RECORD_DURATION_S", seconds)


def _probe_streams(path):
    out = subprocess.run([ffmpeg_executable(), "-hide_banner", "-i", str(path)],
                         capture_output=True, text=True).stderr
    return "Video: h264" in out, "Audio: aac" in out


@needs_ffmpeg
def test_record_video_with_mic_produces_h264_and_aac(tmp_path, monkeypatch):
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    frames = [_real_jpeg(i) for i in range(4)]
    with _Feeder(nodes, audio=True, frames=frames):
        admitted = plugin.dispatch("record_video", {})
        assert admitted["ok"] and admitted["state"] == "queued"
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    action_id, status, result = notified[0]
    assert status == "completed", result
    assert action_id == admitted["action_id"]
    path = Path(result["file_path"])
    assert path.parent == tmp_path / "archive" / "videos" and path.suffix == ".mp4"
    assert _probe_streams(path) == (True, True)
    assert result["include_audio"] is True and result["audio_source"] == "mic"
    # The probe's level readings reach the result, as on A3.
    assert isinstance(result["audio_rms_db"], float) and isinstance(result["audio_peak_db"], float)
    assert result["audio_state"] == "ok"
    assert result["audio_gap_s"] < 0.1 and result["audio_reanchors"] == 0
    assert result["frames"] >= 20
    assert result["channel_reply_path"].endswith("videos/" + path.name)
    assert not nodes.owners and nodes.bridge._taps == {}
    assert [e[0] for e in nodes.events] == ["acquire", "release"]
    assert _ours(nodes.events[0][2]) and nodes.pull_stops == 1


@needs_ffmpeg
def test_photo_during_recording_keeps_the_recording_pull(tmp_path, monkeypatch):
    """A photo must not release the recording's hold on the front lane."""
    _short(monkeypatch, 3)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    frames = [_real_jpeg(i) for i in range(3)]
    with _Feeder(nodes, audio=False, frames=frames):
        admitted = plugin.dispatch("record_video", {"include_audio": False})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: nodes.camera_active(LANE), 5)
        time.sleep(0.5)
        photo = plugin.dispatch("capture_photo", {"image_name": "mid_take"})
        assert photo["ok"], photo
        assert nodes.camera_active(LANE) and nodes.pull_stops == 0
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    owners = {owner for _kind, _lane, owner in nodes.events}
    assert len(owners) == 2 and all(_ours(owner) for owner in owners)
    assert nodes.pull_stops == 1 and not nodes.owners


@needs_ffmpeg
def test_record_video_reports_a_missing_encoder(tmp_path, monkeypatch):
    """No ffmpeg on the box is ENCODER_UNAVAILABLE, not a TypeError."""
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    monkeypatch.setattr(recording, "ffmpeg_executable", lambda: None)
    with _Feeder(nodes, audio=False, frames=[_real_jpeg(1)]):
        admitted = plugin.dispatch("record_video", {"include_audio": False})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "error" and result["code"] == "ENCODER_UNAVAILABLE"
    assert not list((tmp_path / "videos").glob("*.mp4"))


@needs_ffmpeg
def test_record_video_without_mic_capture_records_silent_video(tmp_path, monkeypatch):
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=False, frames=[_real_jpeg(1)]):
        admitted = plugin.dispatch("record_video", {"include_audio": True})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    assert _probe_streams(result["file_path"]) == (True, False)
    assert result["include_audio"] is False
    assert result["audio_state"] == "mic_not_capturing"
    assert plugin.dispatch("info", {})["last_mic_probe"]["audio_state"] == "mic_not_capturing"


@needs_ffmpeg
def test_silent_mic_records_video_and_reports_no_signal(tmp_path, monkeypatch):
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=True, silent=True, frames=[_real_jpeg(3)]):
        admitted = plugin.dispatch("record_video", {})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    assert result["include_audio"] is False and result["audio_state"] == "no_signal"
    assert _probe_streams(result["file_path"]) == (True, False)


@needs_ffmpeg
def test_mic_dying_mid_take_is_reported_as_interrupted(tmp_path, monkeypatch):
    _short(monkeypatch, 3)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=True, audio_stops_after_s=1.0, frames=[_real_jpeg(4)]):
        admitted = plugin.dispatch("record_video", {})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    assert result["include_audio"] is True and result["audio_state"] == "interrupted"
    assert result["audio_gap_s"] > 0.5
    assert _probe_streams(result["file_path"]) == (True, True)


def test_plugin_exposes_the_tool_name_as_prefix(tmp_path):
    plugin, _ = _plugin(tmp_path, FakeNodes())
    assert S10VisionCapturePlugin.PREFIX == "vision_capture" == plugin.get_tool()["name"]


def test_stop_during_the_mic_probe_cancels_cleanly(tmp_path, monkeypatch):
    """A stop inside the probe window ends the take promptly, without a crash."""
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes, mic_window_s=2.0)
    raw = []
    original = plugin._record_av

    def spy(session):
        try:
            result = original(session)
        except Exception as exc:  # RecordingSlot would hide this as a cancel
            raw.append(repr(exc))
            raise
        raw.append(result)
        return result

    plugin._record_av = spy
    admitted = plugin.dispatch("record_video", {"include_audio": True})
    plugin.response_sent(admitted["action_id"])
    time.sleep(0.2)
    started = time.monotonic()
    assert plugin.dispatch("stop", {})["ok"]
    assert _wait(lambda: notified, 5)
    assert time.monotonic() - started < 1.5  # did not sit out the 2 s window
    assert raw and isinstance(raw[0], dict), raw
    assert raw[0]["code"] == "RECORD_CANCELLED"
    _, status, result = notified[0]
    assert status == "cancelled" and result["code"] == "RECORD_CANCELLED"
    assert not nodes.owners and nodes.bridge._taps == {}


@needs_ffmpeg
def test_include_audio_false_skips_the_probe(tmp_path, monkeypatch):
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=True, frames=[_real_jpeg(2)]):
        admitted = plugin.dispatch("record_video", {"include_audio": False})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "completed", result
    assert _probe_streams(result["file_path"]) == (True, False)
    assert result["audio_state"] == "disabled"
    assert plugin.dispatch("info", {})["last_mic_probe"] is None


def test_one_recording_at_a_time_and_stop_cancels(tmp_path, monkeypatch):
    _short(monkeypatch, 10)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=False):
        first = plugin.dispatch("record_video", {"include_audio": False})
        plugin.response_sent(first["action_id"])
        busy = plugin.dispatch("record_video", {"include_audio": False})
        assert busy["code"] == "RECORD_IN_PROGRESS" and busy["action_id"] == first["action_id"]
        time.sleep(0.5)
        assert plugin.dispatch("stop", {})["ok"]
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "cancelled" and result["code"] == "RECORD_CANCELLED"
    assert list((tmp_path / "archive" / "videos").glob("*.mp4")) == []
    assert not nodes.owners and nodes.bridge._taps == {}


def test_no_front_frames_fails_with_video_unavailable(tmp_path, monkeypatch):
    _short(monkeypatch)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes, frame_wait_s=0.5)
    admitted = plugin.dispatch("record_video", {"include_audio": False})
    plugin.response_sent(admitted["action_id"])
    assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "error" and result["code"] == "VIDEO_UNAVAILABLE"
    assert not nodes.owners


def test_record_video_fails_fast_when_the_front_stream_is_unconfigured(tmp_path, monkeypatch):
    """Same rule as the photo path: acquire_camera False is a config error."""
    _short(monkeypatch)
    nodes = FakeNodes()
    nodes.acquire_camera = lambda lane, owner="card": False
    released = []
    nodes.release_camera = lambda lane, owner="card": released.append(owner)
    plugin, notified = _plugin(tmp_path, nodes, frame_wait_s=5.0)
    started = time.monotonic()
    admitted = plugin.dispatch("record_video", {"include_audio": False})
    plugin.response_sent(admitted["action_id"])
    assert _wait(lambda: notified)
    assert time.monotonic() - started < 2.0  # did not sit out frame_wait_s
    _, status, result = notified[0]
    assert status == "error" and result["code"] == "CAMERA_UNAVAILABLE"
    assert "RTSP" in result["message"] and "camera_front" in result["message"]
    assert released == []  # never held, so never released


def test_stalled_camera_fails_with_video_interrupted(tmp_path, monkeypatch):
    _short(monkeypatch, 6)
    nodes = FakeNodes()
    plugin, notified = _plugin(tmp_path, nodes)
    with _Feeder(nodes, audio=False, stop_video_after_s=0.5):
        admitted = plugin.dispatch("record_video", {"include_audio": False})
        plugin.response_sent(admitted["action_id"])
        assert _wait(lambda: notified)
    _, status, result = notified[0]
    assert status == "error" and result["code"] == "VIDEO_INTERRUPTED"


def test_first_sample_stamp_at_origin_is_not_clipped():
    """A chunk whose first sample is at the origin must start the WAV at 0."""
    wav = _Wav()
    origin = 5_000_000_000
    timeline = media_collect.AudioTimeline(wav, origin, 1)
    assembler = media_collect.SampleClockAssembler(timeline)
    assembler.add(origin, struct.pack("<512h", *([1234] * 512)))
    assert timeline.position == 512 and timeline.padded == 0 and timeline.trimmed == 0
    assert struct.unpack("<h", bytes(wav.data[:2]))[0] == 1234


def test_bridge_tap_failures_are_throttled(capsys):
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}

    def broken(_message):
        raise RuntimeError("boom")

    bridge.add_tap("camera_front", broken)
    for _ in range(150):
        bridge._run_taps("camera_front", object())
    lines = [line for line in capsys.readouterr().out.splitlines() if "tap failed" in line]
    assert len(lines) == 2 and "count=1:" in lines[0] and "count=100:" in lines[1]


def test_bridge_tap_failure_counts_are_per_tap_and_reset_on_recovery(capsys):
    """A recovery resets that tap's own count, not its sibling's.

    One tap breaks twice around a healthy stretch while another keeps
    failing: the recovered tap's second failure is logged as count=1 again,
    and the sibling's successes neither erase nor inherit the count.
    """
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}

    def flaky(_message):
        flaky.calls += 1
        if flaky.calls != 2:            # fails on the 1st and 3rd delivery
            raise RuntimeError("boom")
    flaky.calls = 0

    def broken(_message):
        raise RuntimeError("boom")

    bridge.add_tap("camera_front", flaky)
    bridge.add_tap("camera_front", broken)
    for _ in range(3):
        bridge._run_taps("camera_front", object())
    lines = [line for line in capsys.readouterr().out.splitlines() if "tap failed" in line]
    counts = [line.split("count=")[1].split(":", 1)[0] for line in lines]
    assert counts == ["1", "1", "1"]


def test_remove_tap_drops_the_tap_s_failure_entry():
    """A removed tap's count does not outlive the tap.

    The key holds the callback, and through it whatever the callback
    closes over, so leaving the entry behind would pin a failed take's
    buffer until close().
    """
    bridge = CoreBridge.__new__(CoreBridge)
    bridge._taps = {}
    bridge._taps_lock = threading.Lock()
    bridge._tap_failures = {}

    def broken(_message):
        raise RuntimeError("boom")

    bridge.add_tap("camera_front", broken)
    bridge._run_taps("camera_front", object())
    assert bridge._tap_failures
    bridge.remove_tap("camera_front", broken)
    assert bridge._tap_failures == {}


def test_input_buffer_rejects_stale_stamps():
    buffer = recording.InputBuffer()
    buffer.put("video", time.time_ns() - 5_000_000_000, _jpeg())
    with pytest.raises(media_collect.RecordingError) as raised:
        buffer.get(0.01)
    assert raised.value.code == "INVALID_MEDIA_TIMESTAMP"


def test_encoder_command_spells_vfr_by_ffmpeg_version():
    def flag(**options):
        command = recording.encoder_command(Path("frames.ffconcat"), None, Path("o.mp4"), 10, **options)
        return "-fps_mode" if "-fps_mode" in command else "-vsync"
    # The image's apt ffmpeg is 4.4 (no -fps_mode); A3's pinned wheel is ffmpeg 9
    # (no -vsync). Each gets the spelling it accepts.
    assert flag(fps_mode=False) == "-vsync" and flag(fps_mode=True) == "-fps_mode"
    command = recording.encoder_command(Path("frames.ffconcat"), None, Path("o.mp4"), 10)
    assert command[command.index("-crf") + 1] == "18"
    assert command[command.index("-enc_time_base:v") + 1] == "1:1000"
    assert command[command.index("-x264-params") + 1] == "fps=30/1:force-cfr=0"
    assert command[command.index("-c:v") + 1] == "libx264"
    with_audio = recording.encoder_command(Path("f"), Path("a.wav"), Path("o.mp4"), 10)
    assert with_audio[with_audio.index("-c:a") + 1] == "aac"


def test_concat_list_carries_real_frame_durations(tmp_path):
    frames = [(0.0, "000000.jpg"), (0.07, "000001.jpg"), (0.2, "000002.jpg")]
    listing, kept = recording.prepare_frames(tmp_path, frames, 1)
    assert kept == 3
    lines = listing.read_text().splitlines()
    assert lines == ["ffconcat version 1.0",
                     "file '000000.jpg'", "duration 0.070",
                     "file '000001.jpg'", "duration 0.130",
                     "file '000002.jpg'", "duration 0.800",
                     "file '000002.jpg'"]
    # Same-millisecond frames keep the first instead of aborting the take.
    listing, kept = recording.prepare_frames(
        tmp_path, [(0.0, "a"), (0.1001, "b"), (0.1004, "c"), (0.2, "d")], 1)
    assert kept == 3 and "file 'c'" not in listing.read_text()


def test_pcm_overlap_beyond_250ms_is_a_clock_fault():
    """Same rule as the A3 copy: a stamp 300 ms behind the timeline is rejected."""
    wav = _Wav()
    origin = 1_000_000_000
    timeline = media_collect.AudioTimeline(wav, origin, 2)
    half_second = struct.pack("<8000h", *([5] * 8000))
    timeline.add(origin + 500_000_000, half_second)
    with pytest.raises(media_collect.RecordingError) as raised:
        timeline.add(origin + 200_000_000 + 1, struct.pack("<512h", *([5] * 512)))
    assert raised.value.code == "INVALID_MEDIA_TIMESTAMP"
