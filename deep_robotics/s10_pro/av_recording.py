"""S10 Pro input for the shared recorder: ``CoreBridge`` taps on two lanes.

The A3 recorder subscribes to the camera topic with its own rclpy node. The S10
driver publishes the front camera and the microphone into Agent Core's DDS
domain from loopback-only bridge processes, so a second subscriber inside the
driver would need its own DDS profile. Instead both inputs come from
``CoreBridge`` taps: the bridge hands the recorder each message object before
it is queued for DDS, with the stamp the publisher put in the header.

The recording loop, buffering and encoding live in ``common/av_recording.py``
and ``common/media_collect.py``. This module only supplies the input source
the card hands to them.
"""

from typing import Callable, Optional

from common.av_recording import (  # the shared recorder, re-exported for the card and its tests
    InputBuffer, RecordingHost, encoder_command, prepare_frames, record_av)
from common.media_collect import RecordingError, SampleClockAssembler

# The names above are the shared recorder's; they are re-exported so the card
# and its tests keep one module to import. ``ffmpeg_executable`` is looked up
# through the shared module, so patch ``common.av_recording`` for that.
__all__ = ["RecordingHost", "record_av", "BridgeInput", "message_stamp_ns",
           "SampleClockAssembler", "InputBuffer", "prepare_frames", "encoder_command"]


def message_stamp_ns(message):
    """ROS header stamp of *message* in nanoseconds, or 0 when absent."""
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0
    return int(getattr(stamp, "sec", 0)) * 1_000_000_000 + int(getattr(stamp, "nanosec", 0))


class BridgeInput:
    """Input source for :class:`RecordingHost`: the bridge's video and mic lanes.

    ``start(put)`` keeps the front RTSP pull alive for the take and adds a tap
    per lane; every message is handed to ``put`` with its header stamp.
    ``stop()`` removes the taps and releases the camera. It is idempotent, so
    the recorder may call it after a successful collection and again during
    cleanup.

    The S10 mic stamps are SSH arrival times, so PCM is placed on a sample
    clock: see ``SampleClockAssembler``.
    """

    def __init__(self, bridge, video_lane, audio_lane, *, collect_audio=True,
                 acquire_camera: Optional[Callable[[], Optional[bool]]] = None,
                 release_camera: Optional[Callable[[], None]] = None,
                 unconfigured_message="The camera stream is not configured"):
        self._bridge = bridge
        self._video_lane = video_lane
        self._audio_lane = audio_lane
        self._unconfigured_message = unconfigured_message
        self._collect_audio = collect_audio
        self._acquire_camera = acquire_camera
        self._release_camera = release_camera
        self._taps = []
        self._camera_held = False
        self.started = False

    def start(self, put):
        if self.started:
            return
        if self._acquire_camera is not None:
            # False: the lane has no RTSP URL or media_workers is off. Waiting
            # start_timeout_s for a frame that cannot come would misreport a
            # config error as a slow stream.
            if self._acquire_camera() is False:
                raise RecordingError("CAMERA_UNAVAILABLE", self._unconfigured_message)
            self._camera_held = True

        def on_video(message):
            put("video", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

        def on_audio(message):
            put("audio", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

        try:
            self._bridge.add_tap(self._video_lane, on_video)
            self._taps.append((self._video_lane, on_video))
            if self._collect_audio:
                self._bridge.add_tap(self._audio_lane, on_audio)
                self._taps.append((self._audio_lane, on_audio))
        except Exception:
            self.stop()
            raise
        self.started = True

    def stop(self):
        taps, self._taps = self._taps, []
        for lane, callback in taps:
            try:
                self._bridge.remove_tap(lane, callback)
            except Exception:
                pass
        if self._camera_held and self._release_camera is not None:
            self._camera_held = False
            try:
                self._release_camera()
            except Exception as exc:
                print(f"[vision_capture] release_camera failed: {exc}", flush=True)
        self.started = False
