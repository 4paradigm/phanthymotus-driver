"""Capture media from an existing RGB feed."""
from contextlib import contextmanager, ExitStack
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from threading import Lock
import time
from uuid import uuid4

from agilex.piper.camera_worker import MAX_FRAME_BYTES

MAX_DURATION_S = 30
DEFAULT_RECORDING_FPS = 15
MAX_RECORDING_FPS = 30
ENCODE_TIMEOUT_S = 20
MAX_CAPTURE_BYTES = 64 * 1024 * 1024
MAX_SAVED_BYTES = 1024 * 1024 * 1024
FRAME_MAX_AGE_S = 2


@contextmanager
def rgb_topic(ros2, topic, domain):
    if ros2 is None:
        raise RuntimeError("The configured RGB topic requires ROS.")
    context, executor = ((ros2.ctx_robot, ros2.executor_robot) if domain == "robot"
                         else (ros2.ctx_core, ros2.executor_core))
    if context is None:
        raise RuntimeError(f"The configured RGB topic requires the {domain} ROS context.")
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    frame, lock = None, Lock()

    def receive(message):
        nonlocal frame
        payload = bytes(message.data)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        if (not 0 <= time.time() - stamp <= FRAME_MAX_AGE_S or len(payload) > MAX_FRAME_BYTES
                or not payload.startswith(b'\xff\xd8') or not payload.endswith(b'\xff\xd9')):
            return
        with lock:
            if frame is None or stamp > frame[1]:
                frame = payload, stamp

    def latest():
        with lock:
            return frame if frame and 0 <= time.time() - frame[1] <= FRAME_MAX_AGE_S else None

    with ExitStack() as cleanup:
        node = Node("piper_media_" + uuid4().hex, context=context)
        cleanup.callback(node.destroy_node)
        node.create_subscription(CompressedImage, topic, receive, qos_profile_sensor_data)
        executor.add_node(node)
        cleanup.callback(executor.remove_node, node)
        yield latest


def wait_for_frame(latest, cancel):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        _check_cancelled(cancel)
        frame = latest()
        if frame is not None:
            return frame
        cancel.wait(.05)
    raise RuntimeError("No current RGB frames. Check the configured camera stream.")


def _check_cancelled(cancel):
    if cancel.is_set():
        raise RuntimeError("Recording cancelled.")


def _encode(encoder, source, target, fps, frames, cancel):
    command = [encoder, "-nostdin", "-loglevel", "error", "-xerror", "-progress", "pipe:1",
               "-f", "mjpeg", "-framerate", str(fps),
               "-i", str(source), "-an", "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2",
               "-c:v", "libx264", "-preset", "ultrafast", "-threads", "2", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(target)]
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
        deadline = time.monotonic() + ENCODE_TIMEOUT_S
        try:
            while True:
                _check_cancelled(cancel)
                if time.monotonic() >= deadline:
                    raise TimeoutError("Video encoding timed out.")
                try:
                    progress, error = process.communicate(timeout=.1)
                    break
                except subprocess.TimeoutExpired:
                    continue
            if process.returncode:
                raise RuntimeError("Video encoding failed: " + error.decode(errors="replace")[-240:])
            stats = dict(line.split(b"=", 1) for line in progress.splitlines() if b"=" in line)
            if stats.get(b"frame", b"").strip() != str(frames).encode("ascii"):
                raise RuntimeError("Video encoding did not preserve the captured frame count.")
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()


def record_video(latest, fps, data_dir, duration, cancel, lifecycle):
    encoder = shutil.which("ffmpeg")
    if not encoder:
        raise RuntimeError("The video encoder is unavailable. FFmpeg is required.")
    wait_for_frame(latest, cancel)
    directory = data_dir / "videos"
    directory.mkdir(parents=True, exist_ok=True)
    stored_bytes = sum(path.stat().st_size for path in directory.glob("rgb_*.mp4") if path.is_file())
    if stored_bytes >= MAX_SAVED_BYTES or shutil.disk_usage(directory).free < 2 * MAX_CAPTURE_BYTES:
        raise RuntimeError("Insufficient recording space in the PiPER data directory.")
    output = directory / f"rgb_{uuid4().hex}.mp4"
    with TemporaryDirectory(prefix=".recording-", dir=directory) as work:
        source, target = Path(work) / "frames.mjpeg", Path(work) / "video.mp4"
        start = time.monotonic()
        size = 0
        unique_source_frames = 0
        last_stamp = None
        frames = duration * fps
        with source.open("wb") as stream:
            for index in range(frames):
                cancel.wait(max(0., start + index / fps - time.monotonic()))
                _check_cancelled(cancel)
                if time.monotonic() >= start + duration:
                    raise RuntimeError("Could not collect video frames at the requested pace.")
                frame = latest()
                if frame is None:
                    raise RuntimeError("The RGB camera stopped providing fresh frames.")
                payload, stamp = frame
                if stamp != last_stamp:
                    unique_source_frames += 1
                    last_stamp = stamp
                size += len(payload)
                if size > MAX_CAPTURE_BYTES:
                    raise RuntimeError("Recording is too large. Use a shorter duration.")
                stream.write(payload)
        cancel.wait(max(0., start + duration - time.monotonic()))
        _check_cancelled(cancel)
        _encode(encoder, source, target, fps, frames, cancel)
        video_size = target.stat().st_size
        if not video_size or stored_bytes + video_size > MAX_SAVED_BYTES:
            raise RuntimeError("Cannot save the recording within the available video storage.")
        with lifecycle:
            _check_cancelled(cancel)
            target.replace(output)
    return {"state": "completed", "media_type": "video", "filename": output.name,
            "file_path": str(output), "duration_s": duration, "size_bytes": video_size,
            "fps": fps, "frames": frames, "unique_source_frames": unique_source_frames}
