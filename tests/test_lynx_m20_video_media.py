"""Run the M20 recorder with real FFmpeg, using synthetic HEVC unless a test URL is supplied."""

import json
import os
import shutil
import subprocess
import time
from pathlib import Path
from queue import Queue

import pytest

from common import snapshot_archive
from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.vision_capture import COMPLETION_TIMEOUT_S, MAX_VIDEO_BYTES, M20VisionCapturePlugin


@pytest.fixture(scope="module")
def source(tmp_path_factory):
    url = os.environ.get("M20_TEST_FRONT_RTSP")
    if not (shutil.which("ffmpeg") and shutil.which("ffprobe")):
        if url:
            pytest.fail("RTSP validation requires ffmpeg and ffprobe")
        pytest.skip("Install ffmpeg and ffprobe to exercise real video encoding")
    if url:
        return url
    encoders = subprocess.check_output(["ffmpeg", "-hide_banner", "-encoders"], text=True, timeout=10)
    if "libx265" not in encoders:
        pytest.skip("Synthetic HEVC source requires the libx265 encoder")
    clip = tmp_path_factory.mktemp("hevc") / "source.mp4"
    pattern = "testsrc2=s=320x180:r=30:d=1"
    if os.environ.get("M20_TEST_VIDEO_STRESS") == "1":
        # Temporal noise makes an uncapped ultrafast encode exceed 64 MiB.
        pattern = "testsrc2=s=1920x1080:r=30:d=2,noise=alls=26:allf=t+u"
    subprocess.run([
        "ffmpeg", "-nostdin", "-v", "error", "-f", "lavfi", "-i", pattern,
        "-an", "-c:v", "libx265", "-preset", "ultrafast", "-crf", "16",
        "-x265-params", "pools=2:log-level=error:keyint=30",
        str(clip),
    ], check=True, timeout=30)
    return clip


@pytest.mark.parametrize("seconds", [1, 30])
def test_h265_to_playable_mp4(source, seconds, tmp_path, monkeypatch):
    if isinstance(source, Path):
        if seconds == 30 and os.environ.get("M20_TEST_VIDEO_STRESS") != "1":
            pytest.skip("Set M20_TEST_VIDEO_STRESS=1 to run the 30 s synthetic recording")
        # Only replace the network input. Both subprocesses run the real binaries.
        popen = subprocess.Popen

        def local_input(command, **kwargs):
            if "-rtsp_transport" in command:
                i = command.index("-rtsp_transport")
                command = [*command[:i], "-stream_loop", "-1", *command[i + 2:]]
            return popen(command, **kwargs)

        monkeypatch.setattr(subprocess, "Popen", local_input)

    events = Queue()
    monkeypatch.setattr(snapshot_archive, "acp_notify", lambda *args, **kw: events.put(args))
    bundle = DriverBundle([M20VisionCapturePlugin(str(source), {"output_dir": tmp_path})])
    before = os.times()
    started = time.monotonic()
    try:
        reply = bundle.dispatch("vision_capture", {"action": "record_video", "duration_s": seconds})
        bundle.action_response_sent(reply["action_id"])
        _, status, result, _ = events.get(timeout=COMPLETION_TIMEOUT_S)
        elapsed = time.monotonic() - started
        after = os.times()
        cpu_s = (after.children_user - before.children_user) + (after.children_system - before.children_system)
        assert status == "completed", result
    finally:
        bundle.stop_all()

    path = result["file_path"]
    assert 0 < Path(path).stat().st_size == result["size"] < MAX_VIDEO_BYTES
    # Counting frames decodes the entire file. Fail even if ffprobe reports a plausible duration.
    probe = subprocess.run([
        "ffprobe", "-v", "error", "-count_frames", "-show_entries",
        "format=format_name:stream=codec_name,pix_fmt,width,height,avg_frame_rate,duration,nb_read_frames",
        "-of", "json", path,
    ], check=True, capture_output=True, text=True, timeout=60)
    assert not probe.stderr
    media = json.loads(probe.stdout)
    assert "mp4" in media["format"]["format_name"].split(",")
    video, = media["streams"]
    assert (video["codec_name"], video["pix_fmt"]) == ("h264", "yuv420p")
    assert float(video["duration"]) == result["recorded_duration_s"]
    assert int(video["nb_read_frames"]) > 0
    if isinstance(source, Path):
        assert int(video["nb_read_frames"]) == 30 * seconds
        assert result["recorded_duration_s"] == pytest.approx(seconds, abs=1 / 30)
    drift = result["recorded_duration_s"] - seconds
    print(f"requested={seconds}s elapsed={elapsed:.3f}s drift={drift:+.3f}s size={result['size']} bytes "
          f"child_cpu={100 * cpu_s / elapsed:.1f}% {video}")
