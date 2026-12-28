"""S10 Pro recording input for ``vision_capture``.

The S10 driver publishes the front camera and the microphone into Agent Core's
DDS domain from loopback-only bridge processes, so a second subscriber inside
the driver would need its own DDS profile. :class:`BridgeInput` taps
``CoreBridge`` in process instead: the bridge hands each message object to the
recorder before it is queued for DDS, with the stamp the publisher put in the
header. :class:`SampleClockAssembler` places the microphone's PCM, whose stamps
are SSH arrival times.

The recorder itself (``common/av_recording.py``, ``common/media_collect.py``)
is not S10-specific.
"""

from typing import Callable, Optional

from common.media_collect import MAX_GAP_S, RATE, RecordingError


class SampleClockAssembler:
    """Lay arecord chunks back to back; re-anchor only on a real gap.

    The chunk stamps come from arrival times, so their spacing jitters with SSH
    and scheduling while the samples themselves are continuous. Stamps mark the
    first sample; the timeline wants the last, so each is shifted by the chunk
    duration. The first chunk anchors the clock; each later chunk is placed
    right after the previous one. When a chunk arrives more than ``MAX_GAP_S``
    after the sample clock says it should have ended, samples were lost
    upstream: the clock jumps to the arrival time and the timeline pads the
    hole with silence.
    """

    def __init__(self, timeline):
        self.timeline = timeline
        self.clock_end_ns = None
        self.reanchors = 0

    def mark_interrupted(self):
        self.timeline.mark_interrupted()

    def add(self, stamp_ns, pcm):
        """*stamp_ns* is the chunk's first-sample time, as audio.py publishes it."""
        if not pcm or len(pcm) % 2 or len(pcm) > RATE * 2:
            raise RecordingError("INVALID_AUDIO", "Expected bounded mono 16 kHz s16le PCM")
        duration_ns = round(len(pcm) // 2 * 1e9 / RATE)
        stamped_end = stamp_ns + duration_ns
        if self.clock_end_ns is None:
            placed = stamped_end
        else:
            placed = self.clock_end_ns + duration_ns
            if stamped_end - placed > MAX_GAP_S * 1e9:
                placed = stamped_end
                self.reanchors += 1
        self.clock_end_ns = placed
        self.timeline.add(placed, pcm)

    def finish(self):
        return {**self.timeline.finish(),
                "audio_timestamp_mode": "arrival_anchored_sample_clock",
                "audio_reanchors": self.reanchors}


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
            # The recorder muxes mono 16 kHz s16le PCM. audio.py is the only
            # publisher on the mic lane today; anything else is ignored here
            # instead of reaching the buffer, where it would end the take.
            if getattr(message, "format", None) != "audio/pcm-16k":
                return
            put("audio", message_stamp_ns(message), bytes(getattr(message, "data", b"") or b""))

        try:
            self._bridge.add_tap(self._video_lane, on_video)
            self._taps.append((self._video_lane, on_video))
            if self._collect_audio:
                self._bridge.add_tap(self._audio_lane, on_audio)
                self._taps.append((self._audio_lane, on_audio))
        except Exception:
            # Report why the start failed, not a cleanup error on top of it;
            # record_av calls stop() again in its cleanup and retries there.
            try:
                self.stop()
            except Exception:
                pass
            raise
        self.started = True

    def stop(self):
        """Remove the taps and release the camera.

        Raises when a tap or the camera could not be released, and keeps what
        is still held, so the recorder's cleanup can call ``stop()`` again and
        retry instead of leaving the front lane held by a finished take.
        """
        kept = []
        for lane, callback in self._taps:
            try:
                self._bridge.remove_tap(lane, callback)
            except Exception:
                kept.append((lane, callback))
        self._taps = kept
        failure = None
        if self._camera_held and self._release_camera is not None:
            try:
                self._release_camera()
                self._camera_held = False
            except Exception as exc:
                print(f"[vision_capture] release_camera failed: {exc}", flush=True)
                failure = exc
        self.started = False
        if failure is not None:
            raise failure
        if kept:
            raise RuntimeError(f"could not remove {len(kept)} bridge tap(s)")
