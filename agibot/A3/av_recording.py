"""A3 input for the shared recorder: an rclpy node plus the device's audio tap.

A3 cameras are relayed (Jazzy→Humble) and publish to
``/agibot_a3/camera_chest_front_d457_rgb`` with ROS wall-clock stamps. Audio is
on ``/agibot_a3/mic/audio`` (pcm-16k, 16 kHz).

The recording loop, buffering and encoding live in ``common/av_recording.py``
and ``common/media_collect.py``. This module only supplies the input source the
card hands to them, and keeps A3's two timing facts: the media callback pauses
for ~0.55 s shortly after the node is created (measured 2026-12-02), so the
window opens 1.2 s after reading starts; and the capture endpoint paces mic
chunks, so PCM is placed by paced bursts.
"""

import threading
from typing import Callable, Optional

from common.av_recording import (  # the shared recorder, re-exported for the card and its tests
    InputBuffer, RecordingHost, record_av)
from common.media_collect import AudioBurstAssembler

__all__ = ["RecordingHost", "record_av", "RosNodeInput", "make_input_node",
           "AudioBurstAssembler", "InputBuffer"]

# The media callback pauses for ~0.55 s shortly after the recording node is
# created (measured 2026-12-02). Collect reads both streams for this long
# before it lets the first video frame set the window origin, so the pause
# lands before the window instead of inside it.
RECORD_START_DELAY_S = 1.2


def make_input_node(video_topic, audio_topic, put, context=None, subscribe_audio=True):
    """Subscribe to camera + mic and hand each message to ``put``.

    *context* must be the core-domain context the driver initialised.  The A3
    runtime (vendor_runtime.DualDomainROS2) calls rclpy.init only on its two
    named contexts, never on the default one, so a Node created without a
    context fails at runtime -- and offline tests stub rclpy, so they cannot
    catch it.
    """
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import CompressedImage
    from audio_msgs.msg import AudioChunk

    node = Node("a3_av_capture", context=context)

    def receive(kind, msg):
        data = bytes(msg.data)
        if kind == "audio" and msg.format != "audio/pcm-16k":
            return
        # A truncated video frame is dropped by the shared input buffer.
        put(kind, int(msg.header.stamp.sec) * 1000000000
            + int(msg.header.stamp.nanosec), data)

    subscriptions = [("video", CompressedImage, video_topic, 4)]
    if subscribe_audio:
        subscriptions.append(("audio", AudioChunk, audio_topic, 64))
    try:
        for kind, msg_type, topic, depth in subscriptions:
            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            node.create_subscription(msg_type, topic,
                                     lambda msg, k=kind: receive(k, msg), qos)
    except Exception:
        node.destroy_node()
        raise
    return node


def _pump_audio_tap(tap, put, stop):
    """Feed the device's paced PCM frames to ``put``.

    A3 publishes mic audio through a separate bridge process; on the real robot
    the recorder's own subscription on /agibot_a3/mic/audio never discovered
    that publisher (the camera topic in the same bridge did). The device already
    receives, decodes and paces the same 32 ms frames, so the recorder taps that
    in-process stream instead of opening a second DDS subscription.
    """
    while not stop.is_set():
        try:
            item = tap.get(timeout=0.05)
        except Exception:
            continue
        if item is None:
            return
        stamp_ns, data = item
        # Preserve the publisher's ROS stamp so audio and video line up on the
        # same clock, as the recording result already claims.
        put("audio", stamp_ns, data)


class RosNodeInput:
    """Input source for :class:`RecordingHost`: the camera node and the mic tap.

    ``start(put)`` creates the node on the executor's context and attaches it,
    then registers the device's audio tap and pumps it on a daemon thread.
    ``stop()`` removes the node and ends the tap. It is idempotent, so the
    recorder may call it after a successful collection and again during
    cleanup.
    """

    def __init__(self, *, camera_topic: str, audio_topic: str, executor: object,
                 collect_audio=True,
                 audio_tap_register: Optional[Callable[[], object]] = None,
                 audio_tap_unregister: Optional[Callable[[object], None]] = None):
        self._camera_topic = camera_topic
        self._audio_topic = audio_topic
        self._executor = executor
        self._collect_audio = collect_audio
        self._audio_tap_register = audio_tap_register
        self._audio_tap_unregister = audio_tap_unregister
        self._node = None
        self._tap = None
        self._tap_thread = None
        self._tap_stop = threading.Event()
        self.started = False

    @property
    def context(self):
        return getattr(self._executor, "context", None)

    def start(self, put):
        if self.started:
            return
        try:
            # Create and attach the video node before any audio is consumed.
            self._node = make_input_node(
                self._camera_topic, self._audio_topic, put, context=self.context,
                subscribe_audio=self._collect_audio and self._audio_tap_register is None)
            self._executor.add_node(self._node)
            if self._collect_audio and self._audio_tap_register is not None:
                self._tap = self._audio_tap_register()
                self._tap_thread = threading.Thread(
                    target=_pump_audio_tap, args=(self._tap, put, self._tap_stop),
                    daemon=True, name="a3-av-audio-tap")
                self._tap_thread.start()
        except Exception:
            self.stop()
            raise
        self.started = True

    def stop(self):
        node, self._node = self._node, None
        if node is not None:
            try:
                self._executor.remove_node(node)
            finally:
                node.destroy_node()
        tap, self._tap = self._tap, None
        self._tap_stop.set()
        if tap is not None and self._audio_tap_unregister is not None:
            self._audio_tap_unregister(tap)
        if self._tap_thread is not None:
            self._tap_thread.join(0.5)
            self._tap_thread = None
        self.started = False

