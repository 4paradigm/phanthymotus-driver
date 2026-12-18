"""G1 sound-direction card: speaker side from the built-in offline ASR.

The vendor ASR publishes one JSON per recognised utterance on DDS
``rt/audio_msg`` (``std_msgs::msg::dds_::String_``, vui_service >= 2.0.3.8):
``index``, ``timestamp``, ``text``, ``angle`` (integer 0-180), ``speaker_id``,
``sense``, ``confidence``, ``language``, ``is_final``. The four microphones are
close to a line, so ``angle`` separates left from right but not front from back.
The multicast mic stream is a denoised single channel, so the driver cannot
compute a direction itself; this card only re-expresses the vendor angle.

Output matches Bumi's public ``sound_direction`` topic (``std_msgs/String``
JSON, format ``sensor/sound-direction``): ``fresh`` with ``angle_deg`` in the
robot frame (front 0, left positive, (-180, 180]); ``no_event`` once nothing
new arrived for ``stale_after_s``. The vendor ``timestamp`` has no documented
unit or clock, so the audio window is 0 (untrusted, never used for matching).

The card only reads. Turning toward the speaker is left to a Skill that calls
``loco_relative_move``, so this card never competes for the base.
"""

from __future__ import annotations

import json
import math
import threading
import time

ANGLE_CONVENTION = "robot_front_0_left_positive_ccw"
# Vendor angle 0 lies on one end of the array. Which end is not documented:
# the default must be confirmed on a real G1 (person on the left -> +90).
MAPPINGS = ("zero_right", "zero_left")
DEFAULT_MAPPING = "zero_right"
DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_MIN_CONFIDENCE = 0.0
# Beyond this many degrees off the array normal the speaker is called a side.
CENTER_TOLERANCE_DEG = 15.0
NO_MESSAGE_HINT = ("no ASR result on rt/audio_msg yet: switch the G1 microphone to wake-up "
                   "mode with the app or remote, and check vui_service >= 2.0.3.8")


def map_angle(raw: int, mapping: str) -> float:
    """Vendor 0-180 -> robot frame, front 0 and left positive."""
    return float(raw - 90 if mapping == "zero_right" else 90 - raw)


def side_of(angle_deg: float) -> str:
    if abs(angle_deg) <= CENTER_TOLERANCE_DEG:
        return "center"
    return "left" if angle_deg > 0 else "right"


def _number(value) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


class SoundDirectionTracker:
    """ROS-free state: parse, filter, dedupe and expire vendor ASR events."""

    def __init__(self, mapping: str = DEFAULT_MAPPING,
                 stale_after_s: float = DEFAULT_STALE_AFTER_S,
                 min_confidence: float = DEFAULT_MIN_CONFIDENCE,
                 clock=time.monotonic, wall_clock=time.time):
        if mapping not in MAPPINGS:
            raise ValueError(f"sound_direction mapping must be one of {MAPPINGS}, got {mapping!r}")
        if not _number(stale_after_s) or stale_after_s <= 0:
            raise ValueError("sound_direction stale_after_s must be > 0")
        if not _number(min_confidence) or not 0 <= min_confidence <= 1:
            raise ValueError("sound_direction min_confidence must be within [0, 1]")
        self.mapping = mapping
        self.stale_after_s = float(stale_after_s)
        self.min_confidence = float(min_confidence)
        self._clock = clock
        self._wall_clock = wall_clock
        self._lock = threading.Lock()
        self._last_index = None
        self._last = None          # last fresh observation
        self._last_at = 0.0
        self._observation = {"state": "no_event"}
        self.counts = {"received": 0, "asr": 0, "play_state": 0, "published": 0, "duplicate": 0,
                       "malformed": 0, "invalid_angle": 0, "low_confidence": 0}

    def feed(self, raw_json) -> dict | None:
        """Return the fresh observation to publish, or None when dropped."""
        with self._lock:
            self.counts["received"] += 1
            try:
                data = json.loads(raw_json)
            except (TypeError, ValueError):
                data = None
            if not isinstance(data, dict):
                self.counts["malformed"] += 1
                return None
            # The same topic carries {"play_state": 0|1} for the robot's own
            # playback; it is not an ASR result and must not count as one.
            if "play_state" in data and "angle" not in data:
                self.counts["play_state"] += 1
                return None
            self.counts["asr"] += 1
            index = data.get("index")
            if index is not None and index == self._last_index:
                self.counts["duplicate"] += 1
                return None
            self._last_index = index
            angle = data.get("angle")
            if type(angle) is not int or not 0 <= angle <= 180:
                self.counts["invalid_angle"] += 1
                return None
            confidence = data.get("confidence")
            confidence = float(confidence) if _number(confidence) else None
            if self.min_confidence > 0 and (confidence is None or confidence < self.min_confidence):
                self.counts["low_confidence"] += 1
                return None
            angle_deg = map_angle(angle, self.mapping)
            text = data.get("text")
            observation = {
                "state": "fresh", "trigger": "speech",
                "timestamp_ms": int(self._wall_clock() * 1000),
                "angle_deg": angle_deg,
                "angle_convention": ANGLE_CONVENTION,
                "side": side_of(angle_deg),
                "front_back_ambiguous": True,
                "audio_window_start_us": 0,
                "audio_window_end_us": 0,
                "text": text if isinstance(text, str) else "",
                "confidence": confidence,
                "index": index,
                "vendor_angle": angle,
            }
            self._last = observation
            self._last_at = self._clock()
            self._observation = observation
            self.counts["published"] += 1
            return observation

    def expire(self) -> dict | None:
        """Return ``no_event`` once when the last fresh angle has aged out."""
        with self._lock:
            if self._last is not None and self._clock() - self._last_at >= self.stale_after_s:
                self._last = None
                self._observation = {"state": "no_event"}
                return self._observation
            return None

    def current(self) -> dict:
        with self._lock:
            return dict(self._observation)

    def info(self) -> dict:
        with self._lock:
            observation = dict(self._observation)
            if self._last is not None:
                observation["age_ms"] = round((self._clock() - self._last_at) * 1000)
            result = {"sound_direction": observation, "counts": dict(self.counts),
                      "parameters": {"mapping": self.mapping,
                                     "stale_after_s": self.stale_after_s,
                                     "min_confidence": self.min_confidence}}
            if self.counts["asr"] == 0:
                result["message"] = NO_MESSAGE_HINT
            return result


class SoundDirectionPlugin:
    PREFIX = "sound_direction"

    def __init__(self, plugin_config: dict, namespace: str, executor):
        from rclpy.node import Node
        from std_msgs.msg import String
        from device import _LOW_LAT_QOS

        self._String = String
        self._topic = f"/{namespace}/sound_direction"
        self._tracker = SoundDirectionTracker(
            mapping=plugin_config.get("mapping", DEFAULT_MAPPING),
            stale_after_s=plugin_config.get("stale_after_s", DEFAULT_STALE_AFTER_S),
            min_confidence=plugin_config.get("min_confidence", DEFAULT_MIN_CONFIDENCE))
        self._node = Node("g1_sound_direction")
        self._pub = self._node.create_publisher(String, self._topic, _LOW_LAT_QOS)
        # Re-send non-fresh state so late readers and a lost packet still clear.
        self._node.create_timer(0.5, self._tick)
        executor.add_node(self._node)
        self._subscribed = False
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            self._sub = ChannelSubscriber("rt/audio_msg", String_)
            self._sub.Init(self._on_msg, 10)
            self._subscribed = True
        except Exception as e:
            print(f"[sound_direction] failed to subscribe rt/audio_msg: {e}", flush=True)

    def _publish(self, payload: dict) -> None:
        msg = self._String()
        msg.data = json.dumps(payload)
        self._pub.publish(msg)

    def _on_msg(self, msg) -> None:
        # The SDK's String_ dataclass field is `data` (not the C++ `data_`).
        observation = self._tracker.feed(getattr(msg, "data", None))
        if observation is not None:
            self._publish(observation)

    def _tick(self) -> None:
        cleared = self._tracker.expire()
        if cleared is not None:
            self._publish(cleared)
        elif self._tracker.current()["state"] != "fresh":
            self._publish(self._tracker.current())

    def _topic_out(self) -> list:
        return [{"topic": self._topic, "format": "sensor/sound-direction"}]

    def get_tool(self) -> dict:
        return {
            "name": "sound_direction", "type": "sensor", "multiInstance": False,
            "description": (
                "G1 speaker direction from the built-in ASR: front 0, left positive; "
                "left/right only (front and back are not separable), recognised speech "
                "only, needs the microphone in wake-up mode. Read-only, never turns the robot."),
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["info", "start", "stop"]}}},
            "topic_out": self._topic_out(),
        }

    def start(self) -> None:
        pass  # Passive DDS subscription, started in __init__

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        state = "running" if self._subscribed else "unavailable"
        if action == "start":
            return {"state": state, "topic_out": self._topic_out()}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": state, **self._tracker.info(), "topic_out": self._topic_out()}
        return None
