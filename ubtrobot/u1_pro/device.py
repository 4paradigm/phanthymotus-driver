"""UBTECH U1 Pro ROS 2 adapter.

The cards in this module are Agent capabilities, not a mirror of every SDK
management call. The robot's public ROS graph provides useful contracts:
16 kHz microphone PCM, live speaker PCM input, motion playback, and audio events.
"""

from __future__ import annotations

from collections import OrderedDict
import json
import mmap
import os
import queue
import re
import ssl
import shutil
import struct
import subprocess
import threading
import time
import urllib.request
import uuid
from pathlib import Path
from typing import Any

from common.vendor_runtime import action_schema, jsonable, tool
import face_play as u1_face_play


SERVICE_TIMEOUT = 10.0
AUDIO_ENABLE_TIMEOUT = 2.0
PULSE_SERVER_DEFAULT = "tcp:127.0.0.1:34567"
SPEAKER_BLOCK_MS = 40
SPEAKER_BLOCK_BYTES = 16_000 * 2 * SPEAKER_BLOCK_MS // 1000
SPEAKER_QUEUE_DEPTH = 25
SPEAKER_INPUT_QUEUE_DEPTH = SPEAKER_QUEUE_DEPTH
SPEAKER_PULSE_MAX_LEAD_MS = 80
SPEAKER_WRITER_STALL_TIMEOUT = 2.0
SPEAKER_ACTIVE_WINDOW_S = 0.25
CAMERA_FRAME_TIMEOUT = 3.0
CAMERA_RIGHT_RETRY_TIMEOUT = 5.0
MIC_TOPIC = "/sys/device/audio_in/raw"
MIC_SDK_FIRST_FRAME_TIMEOUT = 1.0
SPEAKER_TOPIC = "/sys/device/audio_out/raw"
AUDIO_FORMAT = "audio/pcm-16k"
PLAYBACK_TOPIC = "/robo/media/subscribe/playback_state"
VIDEO_METADATA_TOPIC = "/robo/video/subscribe/metadata"
SDK_AUDIO_OPEN = "/robo/audio/call/open_stream"
SDK_AUDIO_STATE = "/robo/audio/call/stream_state"
SDK_AUDIO_CLOSE = "/robo/audio/call/close_stream"
MOTION_LIST_SERVICE = "/robo/audio/call/get_motion_info_list"
JPEG_MAX_PIXELS = 1280 * 720

# U1's native text and preset motions share the vendor action queue. Keep
# those calls mutually exclusive while allowing an independent perception TTS
# stream (resource "mouth") to overlap expressions and head motions.
VENDOR_ACTION_RESOURCE = "u1_action"
# Bounded fallback for an early-settled action whose caller never invokes
# `DriverBundle.action_response_sent()` (for example a disconnected HTTP client
# or an older `common.vendor_runtime` without the hook).
EARLY_SETTLE_FALLBACK_S = 1.0
# Keep `x-hooks` lock acquisition and vendor RPCs well inside Agent Core's 5 s
# hook timeout (`call_tool_direct` in `agent-core/src/mcp_client.py`) so a slow
# sibling RPC or unresponsive vendor service never stalls a hook call.
HOOK_RPC_LOCK_TIMEOUT_S = 0.25
HOOK_RPC_TIMEOUT_S = 1.0
# Bound manual `stop`/`cancel`, `queue_action`, and `stop_all()` lock waits so
# container shutdown or user calls cannot stall indefinitely behind a stuck RPC.
STOP_RPC_LOCK_TIMEOUT_S = 2.0
# Background retry cadence when the vendor motion catalog is not yet available at boot.
CATALOG_RETRY_SEC = 5.0


def _filter_motion_table(
    table: dict[str, tuple[str, str]],
    motion_catalog: dict[str, dict[str, Any]] | None,
    catalog_available: bool,
) -> dict[str, tuple[str, str]]:
    """Return *table* filtered to firmware-declared motions when a catalog is authoritative."""
    if not catalog_available:
        return dict(table)
    return {
        name: value
        for name, value in table.items()
        if motion_catalog and value[0] in motion_catalog
    }


class _U1ActionId(str):
    """An action_id that asks `common.vendor_runtime` to call `response_sent()`.

    `common/vendor_runtime.py` forwards strings whose *type* carries
    `response_mark` after the MCP HTTP reply is written; because this is a
    `str` subclass, JSON serialization emits the plain action_id string.
    """

    __slots__ = ()
    response_mark = "u1_action_queued"

EVENT_TOPICS = {"playback_state": PLAYBACK_TOPIC}


def _normalize_pcm16k(message: Any, data: Any) -> bytes:
    """Convert U1 AudioInData PCM to the driver's mono 16 kHz S16LE contract."""
    raw = bytes(data)
    sample_rate = int(getattr(message, "sample_rate", 16000) or 16000)
    channels = max(1, int(getattr(message, "channels", 1) or 1))
    sample_format = str(getattr(message, "sample_format", "S16LE") or "S16LE").upper()
    try:
        import numpy as np
        if sample_format in {"S16LE", "PCM_S16LE", "SIGNED_16"}:
            samples = np.frombuffer(raw[:len(raw) - len(raw) % 2], dtype="<i2").astype(np.float32)
        elif sample_format in {"F32LE", "PCM_F32LE", "FLOAT32"}:
            samples = np.frombuffer(raw[:len(raw) - len(raw) % 4], dtype="<f4") * 32767.0
        else:
            return b""
        if not len(samples):
            return b""
        samples = samples[:len(samples) - len(samples) % channels]
        if channels > 1:
            samples = samples.reshape(-1, channels).mean(axis=1)
        if sample_rate != 16000 and len(samples) > 1:
            target_len = max(1, round(len(samples) * 16000 / sample_rate))
            positions = np.linspace(0, len(samples) - 1, target_len)
            samples = np.interp(positions, np.arange(len(samples)), samples)
        return np.clip(samples, -32768, 32767).astype("<i2").tobytes()
    except Exception:
        return b""


def _sensor_schema() -> dict:
    return {
        "type": "object",
        "properties": {"action": {"type": "string", "enum": ["start", "stop", "info"]}},
        "required": ["action"],
    }


def _event_json(message: Any) -> str:
    if hasattr(message, "data") and isinstance(message.data, str):
        return message.data
    return json.dumps(jsonable(message), ensure_ascii=False)


def _json_value(value: Any) -> Any:
    if isinstance(value, str):
        try:
            return json.loads(value)
        except json.JSONDecodeError:
            return value
    return jsonable(value)


def _event_data(event: Any) -> dict:
    """Unwrap the SDK's JSON event envelope for internal consumers."""
    current = _json_value(event)
    for _ in range(4):
        if not isinstance(current, dict) or "data" not in current:
            break
        nested = _json_value(current["data"])
        if not isinstance(nested, dict):
            break
        current = nested
    return current if isinstance(current, dict) else {}


def _bounded_playback(data: dict) -> dict:
    """Forward only the bounded playback fields needed by Agent Core."""
    allowed = ("uuid", "request_type", "phase", "state", "state_name", "code", "success", "message")
    result = {key: data[key] for key in allowed if key in data}
    if isinstance(result.get("message"), str):
        result["message"] = result["message"][:512]
    if isinstance(result.get("uuid"), str):
        result["uuid"] = result["uuid"][:128]
    return result


def _unwrap_result(value: Any) -> dict:
    """Return the JSON object carried by a Trigger/StringCall response."""
    if isinstance(value, dict):
        result = value
    else:
        result = _decode_vendor_result(value)
    for _ in range(4):
        if not isinstance(result, dict):
            return {}
        nested = result.get("data", result.get("result"))
        if isinstance(nested, str):
            try:
                nested = json.loads(nested)
            except json.JSONDecodeError:
                return result
        if not isinstance(nested, dict):
            return result
        result = nested
    return result


def _stream_config(*values: Any) -> dict:
    """Extract the SDK shared-memory stream fields from nested envelopes."""
    keys = {"stream", "state", "path", "frame_payload_size", "max_frames"}
    merged = {}

    def visit(value):
        if isinstance(value, str):
            try:
                value = json.loads(value)
            except json.JSONDecodeError:
                return
        if isinstance(value, dict):
            merged.update({key: value[key] for key in keys if key in value})
            for child in value.values():
                visit(child)

    for value in values:
        visit(value)
    return merged


def _vendor_action_uuid(result: Any) -> str | None:
    value = _unwrap_result(result)
    for candidate in (value, result):
        if isinstance(candidate, dict):
            data = candidate.get("data")
            if isinstance(data, dict) and data.get("uuid"):
                return str(data["uuid"])[:128]
            if candidate.get("uuid"):
                return str(candidate["uuid"])[:128]
    return None


def _vendor_request_failed(result: Any) -> bool:
    """Recognize both Trigger and SDK JSON error envelopes."""
    if not isinstance(result, dict):
        return False
    if result.get("ok") is False or result.get("success") is False:
        return True
    if result.get("accepted") is False:
        return True
    code = result.get("code")
    if code not in (None, 0, "0", "OK"):
        return True
    data = result.get("data")
    if isinstance(data, dict):
        if data.get("accepted") is False:
            return True
        nested_code = data.get("code")
        if nested_code not in (None, 0, "0", "OK"):
            return True
    return False


class VideoSharedMemoryReader:
    """Read one U1 SDK fixed-slot shared-memory stream."""

    _RING_HEADER = struct.Struct("<8Q")
    _HEADER = struct.Struct("<4Q")

    def __init__(self, config: dict, metadata_getter, frame_callback, *, latest_only=True):
        self.config = dict(config)
        self.metadata_getter = metadata_getter
        self.frame_callback = frame_callback
        self.latest_only = latest_only
        self.skip_backlog = False
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread = None
        self._last_sequence = -1
        self._error = ""

    def start(self, timeout=SERVICE_TIMEOUT):
        self._stop.clear()
        self._ready.clear()
        self._error = ""
        self._thread = threading.Thread(target=self._run, name="u1-video-reader", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            self.stop()
            raise RuntimeError(self._error or "timed out waiting for U1 shared-memory stream")
        if self._error:
            self.stop()
            raise RuntimeError(self._error)

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        self._thread = None

    def _run(self):
        path = str(self.config.get("path", ""))
        payload_size = int(self.config.get("frame_payload_size", 0))
        max_frames = int(self.config.get("max_frames", 0))
        if not path or payload_size <= 0 or max_frames <= 0:
            self._error = "U1 shared-memory stream configuration is incomplete"
            self._ready.set()
            return
        try:
            deadline = time.monotonic() + SERVICE_TIMEOUT
            handle = None
            while not self._stop.is_set() and time.monotonic() < deadline:
                try:
                    handle = open(path, "rb")
                    if os.fstat(handle.fileno()).st_size >= self._RING_HEADER.size:
                        break
                    handle.close()
                    handle = None
                except FileNotFoundError:
                    self._stop.wait(0.05)
            if handle is None:
                raise FileNotFoundError(path)
            with handle, mmap.mmap(handle.fileno(), 0, access=mmap.ACCESS_READ) as shared:
                data_offset = self._RING_HEADER.size
                data_bytes = len(shared) - data_offset
                if data_bytes < (self._HEADER.size + payload_size) * max_frames:
                    raise ValueError("shared-memory ring is smaller than the stream configuration")
                ring = self._RING_HEADER.unpack_from(shared, 0)
                if ring[1] != max_frames or ring[2] != payload_size:
                    raise ValueError("shared-memory ring header does not match stream configuration")
                # U1 aligns each slot to a 64-byte boundary.  The metadata
                # reports payload size only, so deriving the stride from the
                # mapped file is required; using header + payload reads the
                # first slot correctly and then walks into padding/data.
                if data_bytes % max_frames:
                    raise ValueError("shared-memory ring has an invalid slot stride")
                slot_size = data_bytes // max_frames
                if slot_size < self._HEADER.size + payload_size:
                    raise ValueError("shared-memory ring slot is smaller than its payload")
                self._ready.set()
                read_latest = self.latest_only or self.skip_backlog
                while not self._stop.is_set():
                    selected = None
                    write_index, ring_frames, ring_payload = self._RING_HEADER.unpack_from(shared, 0)[:3]
                    if ring_frames != max_frames or ring_payload != payload_size:
                        raise ValueError("shared-memory ring header changed unexpectedly")
                    for index in range(max_frames):
                        offset = data_offset + index * slot_size
                        sequence, timestamp_ns, size = self._HEADER.unpack_from(shared, offset)[:3]
                        if (sequence <= self._last_sequence or sequence >= write_index
                                or not 0 < size <= payload_size):
                            continue
                        if selected is None or (
                                read_latest and sequence > selected[0]) or (
                                not read_latest and sequence < selected[0]):
                            start = offset + self._HEADER.size
                            payload = bytes(shared[start:start + size])
                            after = self._HEADER.unpack_from(shared, offset)[:3]
                            latest_write_index = self._RING_HEADER.unpack_from(shared, 0)[0]
                            if after != (sequence, timestamp_ns, size) or sequence >= latest_write_index:
                                continue
                            selected = (sequence, timestamp_ns, payload)
                    if selected is None:
                        self._stop.wait(0.005)
                    else:
                        self._last_sequence = selected[0]
                        self.frame_callback(selected[2], self.metadata_getter(), selected[1])
                        if not self.latest_only and read_latest:
                            # Discard the pre-existing backlog once, then
                            # consume subsequent audio frames in sequence.
                            read_latest = False
        except FileNotFoundError:
            self._error = f"U1 shared-memory path is unavailable: {path}"
            self._ready.set()
        except Exception as exc:
            self._error = str(exc)[:256]
            self._ready.set()


def _jpeg_from_frame(payload: bytes, metadata: dict) -> bytes:
    """Convert one SDK raw frame to JPEG using only documented metadata."""
    if payload.startswith(b"\xff\xd8\xff"):
        return payload
    from PIL import Image

    width = int(metadata.get("width", 0))
    height = int(metadata.get("height", 0))
    step = int(metadata.get("step", 0))
    encoding = str(metadata.get("encoding", "")).lower().replace("-", "_")
    if width <= 0 or height <= 0:
        raise ValueError("video metadata must contain positive width and height")
    if encoding in {"rgb8", "8uc3"}:
        mode, rawmode, channels = "RGB", "RGB", 3
    elif encoding == "bgr8":
        mode, rawmode, channels = "RGB", "BGR", 3
    elif encoding == "rgba8":
        mode, rawmode, channels = "RGBA", "RGBA", 4
    elif encoding == "bgra8":
        mode, rawmode, channels = "RGBA", "BGRA", 4
    elif encoding in {"mono8", "8uc1"}:
        mode, rawmode, channels = "L", "L", 1
    elif encoding in {"yuv422_yuy2", "yuy2", "yuyv", "yuv422_yuyv"}:
        import numpy as np

        row_bytes = width * 2
        step = step or row_bytes
        if width % 2 or step < row_bytes or len(payload) < step * height:
            raise ValueError("U1 Pro YUY2 frame payload is smaller than metadata dimensions")
        # The physical stream is 2048x1536.  Encoding both full-resolution
        # eyes as JPEG is more expensive than the Agent display needs and
        # causes visible queueing.  Subsample before YUV conversion so the
        # expensive RGB allocation is bounded, rather than resizing after it.
        scale = 2 if width * height > JPEG_MAX_PIXELS else 1
        packed = np.frombuffer(payload, dtype=np.uint8).reshape(height, step)[:, :row_bytes]
        yuyv = packed.reshape(height, width // 2, 4)[::scale, ::scale].astype(np.int32)
        out_height = yuyv.shape[0]
        out_width = yuyv.shape[1] * 2
        y = np.empty((out_height, out_width), dtype=np.int32)
        y[:, 0::2], y[:, 1::2] = yuyv[:, :, 0], yuyv[:, :, 2]
        u = np.repeat(yuyv[:, :, 1], 2, axis=1) - 128
        v = np.repeat(yuyv[:, :, 3], 2, axis=1) - 128
        c = np.maximum(y - 16, 0)
        rgb = np.stack(((298 * c + 409 * v + 128) >> 8,
                        (298 * c - 100 * u - 208 * v + 128) >> 8,
                        (298 * c + 516 * u + 128) >> 8), axis=-1)
        image = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))
        import io
        output = io.BytesIO()
        image.save(output, format="JPEG", quality=75, optimize=False)
        return output.getvalue()
    else:
        raise ValueError(f"unsupported U1 Pro video encoding: {encoding!r}")
    row_bytes = width * channels
    step = step or row_bytes
    if step < row_bytes or len(payload) < step * height:
        raise ValueError("U1 Pro video frame payload is smaller than metadata dimensions")
    # Strip row padding before handing the data to Pillow. The SDK payload is
    # a bounded raw frame, not a ROS Image message, so step is significant.
    packed = b"".join(payload[row * step:row * step + row_bytes] for row in range(height))
    image = Image.frombytes(mode, (width, height), packed, "raw", rawmode)
    if mode == "RGBA":
        image = image.convert("RGB")
    import io
    output = io.BytesIO()
    image.save(output, format="JPEG", quality=75, optimize=False)
    return output.getvalue()


def _acp_notify(action_id: str | None, status: str, result: dict, tool_name: str = "audio") -> None:
    if not action_id:
        return
    base = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool_name,
        "ts": time.time(),
    }).encode()
    request = urllib.request.Request(
        f"{base}/api/acp/complete",
        data=payload,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    context = ssl._create_unverified_context() if base.startswith("https://") else None
    try:
        urllib.request.urlopen(request, timeout=5, context=context).read()
    except Exception:
        safe_id = str(action_id).encode("unicode_escape").decode("ascii")[:128]
        print(f"[U1 ACP] completion request failed for action_id={safe_id}", flush=True)


def _decode_vendor_result(response: Any) -> Any:
    """Decode robo_sdk's JSON envelope while preserving non-JSON responses."""
    success = getattr(response, "success", None)
    value = getattr(response, "message", None)
    if value is None:
        value = getattr(response, "result", response)
    if isinstance(value, str):
        try:
            decoded = json.loads(value)
            if success is False and isinstance(decoded, dict):
                decoded.setdefault("ok", False)
            return decoded
        except json.JSONDecodeError:
            if success is False:
                return {"ok": False, "message": value}
            return {"result": value}
    if success is False:
        return {"ok": False, "message": str(value)}
    return jsonable(value)


class U1Nodes:
    def __init__(self, config: dict, namespace: str, ros) -> None:
        import rclpy
        import rclpy.executors
        from rclpy.context import Context
        try:
            from rclpy.callback_groups import ReentrantCallbackGroup
        except ImportError:
            ReentrantCallbackGroup = None
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from audio_msgs.msg import AudioChunk, AudioInData, AudioInfo, AudioOutData
        from audio_msgs.srv import EnableAudioOut
        from robo_sdk.srv import StringCall
        from std_srvs.srv import Trigger
        from sensor_msgs.msg import CompressedImage
        try:
            from shm_msgs.msg import Image6m
        except ImportError as exc:
            raise RuntimeError("U1 Pro camera runtime is missing shm_msgs/Image6m") from exc

        self.robot = Node("u1_pro_driver", context=ros.ctx_robot)
        self.core = Node("u1_pro_bridge", namespace=namespace, context=ros.ctx_core)
        self._rclpy = rclpy
        self._audio_context = Context()
        audio_domain_id = int(config.get("ros", {}).get("audio_device_domain_id", 2))
        rclpy.init(context=self._audio_context, domain_id=audio_domain_id)
        self._audio_executor = rclpy.executors.MultiThreadedExecutor(context=self._audio_context)
        self.audio_device = Node("u1_pro_audio_device", context=self._audio_context)
        self._audio_executor.add_node(self.audio_device)
        self._audio_thread = threading.Thread(target=self._spin_audio_device, daemon=True,
                                              name="u1-audio-device-ros")
        self._audio_thread.start()
        self._executor_robot = ros.executor_robot
        self._executor_core = ros.executor_core
        self._executor_robot.add_node(self.robot)
        self._executor_core.add_node(self.core)
        self._closed = False
        self.config = config
        self.namespace = namespace
        self.mic_topic = f"/{namespace}/mic/audio"
        self.AudioChunk = AudioChunk
        self.AudioInData = AudioInData
        self.AudioInfo = AudioInfo
        self.AudioOutData = AudioOutData
        self.String = String
        self.CompressedImage = CompressedImage
        self.Image6m = Image6m
        self._speaker_publisher = self.audio_device.create_publisher(AudioOutData, SPEAKER_TOPIC, 10)
        self._speaker_enable_client = self.audio_device.create_client(
            EnableAudioOut, "/sys/device/audio_out/enable")
        self._speaker_enable_request_type = EnableAudioOut.Request
        self._speaker_subscription = None
        self._speaker_forwarding = False
        self._speaker_last_frame_at = float("-inf")
        self._speaker_playing_until = float("-inf")
        self._speaker_uuid = ""
        self._speaker_frames = 0
        self._speaker_enabled = False
        self._speaker_use_pulse = False
        self._speaker_process = None
        # Backpressure the input callback when playback falls behind; never
        # discard PCM blocks, which would make speech discontinuous.
        self._speaker_audio_queue = queue.Queue(maxsize=SPEAKER_QUEUE_DEPTH)
        self._speaker_audio_thread = None
        self._speaker_audio_blocks_dropped = 0
        self._speaker_playback_error = ""
        self._speaker_writer_stop = threading.Event()
        self._speaker_writer_last_progress = time.monotonic()
        self._audio_service_lock = threading.Lock()
        # Image6m callbacks perform a bounded JPEG conversion. Keep them in
        # their own re-entrant group so left/right conversion does not block
        # microphone/audio callbacks on the device executor.
        self._camera_callback_group = ReentrantCallbackGroup() if ReentrantCallbackGroup else None
        self._video_users = 0
        self._video_stream = {}
        self._video_lock = threading.Lock()
        self._video_metadata = {}
        self._video_metadata_lock = threading.Lock()

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._audio_qos = best_effort
        self._speaker_qos = QoSProfile(
            depth=SPEAKER_INPUT_QUEUE_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._sensor_qos = best_effort
        self._camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._mic_publisher = self.core.create_publisher(AudioChunk, self.mic_topic, best_effort)
        self._event_publishers = {}
        self._event_forwarding = {}
        self._mic_forwarding = False
        self._mic_frames = 0
        self._mic_frame_event = threading.Event()
        self._mic_reader = None
        self._mic_stream = {}
        self._mic_stream_open = False
        self._mic_source = None
        self._mic_source_lock = threading.Lock()
        self._mic_pending_topic = None
        self._mic_source_timer = None
        self._mic_subscription = self.audio_device.create_subscription(
            AudioInData, MIC_TOPIC, self._mic_topic_callback, self._audio_qos)
        self._playback_listeners = []
        self._robot_subscriptions = []
        for name, topic in EVENT_TOPICS.items():
            output_topic = f"/{namespace}/u1_pro/{name}"
            self._event_publishers[name] = self.core.create_publisher(String, output_topic, reliable)
            self._robot_subscriptions.append(self.robot.create_subscription(String, topic, self._event_callback(name), reliable))
        self._robot_subscriptions.append(self.robot.create_subscription(String, VIDEO_METADATA_TOPIC, self._metadata_callback, reliable))
        self._clients = {
            "video_open": self.robot.create_client(Trigger, "/robo/video/call/open_stream"),
            "video_state": self.robot.create_client(Trigger, "/robo/video/call/stream_state"),
            "video_close": self.robot.create_client(Trigger, "/robo/video/call/close_stream"),
            "audio_open": self.robot.create_client(Trigger, SDK_AUDIO_OPEN),
            "audio_state": self.robot.create_client(Trigger, SDK_AUDIO_STATE),
            "audio_close": self.robot.create_client(Trigger, SDK_AUDIO_CLOSE),
            # This is the SDK action endpoint used by the deployed U1
            # adapter. The similarly named typed controller service is not
            # usable on the target firmware.
            "play_action": self.robot.create_client(StringCall, "/robo/audio/call/play_action"),
            "motion_list": self.robot.create_client(StringCall, MOTION_LIST_SERVICE),
            "play_text": self.robot.create_client(StringCall, "/robo/audio/call/play_text"),
            "interrupt": self.robot.create_client(Trigger, "/robo/audio/call/interrupt_action_audio"),
            "authorize": self.robot.create_client(StringCall, "/robo/auth/call/authorize"),
            "auth_state": self.robot.create_client(Trigger, "/robo/auth/call/auth_state"),
            "wakeup_enabled": self.robot.create_client(StringCall, "/robo/system/call/set_wakeup_enabled"),
            "wakeup_enabled_state": self.robot.create_client(Trigger, "/robo/system/call/get_wakeup_enabled"),
            "vision_enabled": self.robot.create_client(StringCall, "/robo/system/call/set_vision_enabled"),
            "vision_enabled_state": self.robot.create_client(Trigger, "/robo/system/call/get_vision_enabled"),
            "wakeup_followup": self.robot.create_client(StringCall, "/robo/system/call/set_wakeup_followup"),
            "wakeup_followup_state": self.robot.create_client(Trigger, "/robo/system/call/get_wakeup_followup"),
        }

    def _spin_audio_device(self) -> None:
        while self._rclpy.ok(context=self._audio_context):
            try:
                self._audio_executor.spin_once(timeout_sec=0.1)
            except Exception as exc:
                print(f"[U1 audio ROS] executor callback failed: {str(exc)[:256]}", flush=True)
                time.sleep(0.05)

    def initialize_robot(self) -> None:
        """Authorize the SDK and ensure autonomous behavior switches are off."""
        try:
            auth_state = self.trigger_call("auth_state")
        except Exception:
            auth_state = None
        if (isinstance(auth_state, dict)
                and auth_state.get("code") == "OK"
                and isinstance(auth_state.get("data"), dict)
                and auth_state["data"].get("authorized") is True):
            print("[U1 init] vendor SDK is already authorized", flush=True)
        else:
            U1Nodes._authorize_from_credentials(self)
        for name in ("wakeup_enabled", "wakeup_followup", "vision_enabled"):
            state_name = f"{name}_state"
            try:
                current = U1Nodes._system_enabled_value(self.get_system_enabled(state_name))
            except Exception:
                current = None
            if current is False:
                continue
            try:
                self.set_system_enabled(name, False)
            except Exception:
                # A firmware can reject a redundant set(false); an authoritative
                # readback is enough to establish the required startup state.
                actual = U1Nodes._system_enabled_value(self.get_system_enabled(state_name))
                if actual is not False:
                    raise
        print("[U1 init] autonomous behavior switches are disabled", flush=True)


    def _authorize_from_credentials(self) -> None:
        env_names = {
            "appid": "U1_PRO_APPID",
            "api_key": "U1_PRO_API_KEY",
            "api_secret": "U1_PRO_API_SECRET",
            "device_id": "U1_PRO_DEVICE_ID",
            "license": "U1_PRO_LICENSE",
        }
        auth_config = self.config.get("auth", {})
        values = {
            key: str(auth_config.get(key) or os.environ.get(env_names[key], ""))
            for key in env_names
        }
        auth_file = os.environ.get("U1_PRO_AUTH_FILE") or self.config.get("auth_file")
        if auth_file and any(not value for value in values.values()):
            try:
                file_path = Path(auth_file).resolve()
                file_config = json.loads(file_path.read_text(encoding="utf-8"))
                license_name = file_config.get("license_file")
                license_path = (file_path.parent / license_name).resolve() if license_name else None
                if license_path is None or file_path.parent not in license_path.parents:
                    raise ValueError("license_file must stay next to the auth file")
                file_values = {
                    "appid": file_config.get("appid", ""),
                    "api_key": file_config.get("api_key", ""),
                    "api_secret": file_config.get("api_secret", ""),
                    "device_id": file_config.get("device_id", ""),
                    "license": license_path.read_text(encoding="utf-8"),
                }
                for key, value in file_values.items():
                    if not values[key] and value:
                        values[key] = str(value)
            except (OSError, ValueError, TypeError, json.JSONDecodeError):
                print("[U1 init] authorization file could not be loaded", flush=True)
        missing = [key for key, value in values.items() if not value]
        if missing:
            raise RuntimeError(f"U1 Pro authorization cannot start; missing fields: {', '.join(missing)}")
        try:
            response = self.string_call("authorize", values)
        except Exception as exc:
            raise RuntimeError("U1 Pro authorization request failed") from exc
        if not (isinstance(response, dict)
                and response.get("ok") is True
                and response.get("code") == "OK"
                and isinstance(response.get("data"), dict)
                and response["data"].get("authorized") is True):
            raise RuntimeError("U1 Pro authorization was rejected")
        print("[U1 init] authorization request completed", flush=True)

    def _event_callback(self, name: str):
        def callback(message):
            output = self.String()
            output.data = _event_json(message)
            if name == "playback_state":
                event = _json_value(output.data)
                for listener in tuple(self._playback_listeners):
                    listener(event)
            if not self._event_forwarding.get(name, False):
                return
            self._event_publishers[name].publish(output)
        return callback

    def _metadata_callback(self, message) -> None:
        value = _json_value(_event_json(message))
        with self._video_metadata_lock:
            self._video_metadata = _event_data(value)

    def video_metadata(self) -> dict:
        with self._video_metadata_lock:
            return dict(self._video_metadata)

    def call(self, name: str, request, *, timeout: float = SERVICE_TIMEOUT) -> Any:
        client = self._clients[name]
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service unavailable: {client.srv_name}")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise TimeoutError(f"service timeout: {client.srv_name}")
        return future.result()

    def set_mic_enabled(self, enabled: bool) -> dict:
        if not hasattr(self, "_mic_source_lock"):
            self._mic_source_lock = threading.Lock()
            self._mic_source = None
        if not enabled:
            self.stop_mic_reader()
            close_error = None
            if self._mic_stream_open:
                try:
                    response = self.trigger_call("audio_close")
                    if _vendor_request_failed(response):
                        raise RuntimeError("U1 Pro audio stream close was rejected")
                except Exception as exc:
                    close_error = exc
                self._mic_stream_open = False
            if close_error:
                raise close_error
            return {"state": "idle", "source_topic": MIC_TOPIC}
        if self._mic_stream_open and self._mic_reader is not None:
            self._mic_forwarding = True
            return {"state": "running", "stream": dict(self._mic_stream),
                    "source": "U1 SDK shared-memory stream with device raw-topic fallback"}
        if self._mic_stream_open:
            self.set_mic_enabled(False)
        self._mic_forwarding = False
        self.stop_mic_reader()
        opened = self.trigger_call("audio_open")
        if _vendor_request_failed(opened):
            raise RuntimeError("U1 Pro audio stream open was rejected")
        self._mic_stream_open = True
        try:
            state = self.trigger_call("audio_state")
            if _vendor_request_failed(state):
                raise RuntimeError("U1 Pro audio stream state request was rejected")
            stream = _stream_config(opened, state)
            if not all(stream.get(key) for key in ("path", "frame_payload_size", "max_frames")):
                raise RuntimeError("U1 Pro audio stream state did not provide shared-memory configuration")
            self._mic_frames = 0
            self._mic_frame_event.clear()
            self._mic_stream = stream
            # The device-domain raw topic is a supported fallback on firmware
            # builds where the SDK ring is opened but never populated.
            self._mic_forwarding = True
            # The domain-2 raw topic is the reliable live source on the
            # target adapter. The generic SDK ring may remain empty while it
            # is already publishing on the device topic, so it is optional.
            self._mic_reader = VideoSharedMemoryReader(
                stream, lambda: {}, self._publish_mic_frame)
            self._mic_reader.latest_only = False
            self._mic_reader.skip_backlog = True
            try:
                self._mic_reader.start(timeout=2.0)
                # Opening the ring proves only that it can be mapped. Give it
                # a short first-frame priority window before using the topic.
                self._start_mic_source_timer()
            except Exception:
                # Some firmware opens the SDK stream but only publishes the
                # domain-2 AudioInData topic. Keep that topic fallback alive.
                self._mic_reader = None
                with self._mic_source_lock:
                    self._mic_source = "topic"
                    pending_topic = self._mic_pending_topic
                    self._mic_pending_topic = None
                if pending_topic is not None:
                    self._publish_topic_mic_frame(*pending_topic)
        except Exception as exc:
            self.stop_mic_reader()
            try:
                self.set_mic_enabled(False)
            except Exception as close_exc:
                raise RuntimeError(f"{exc}; microphone stream close failed: {close_exc}") from exc
            raise
        self._mic_forwarding = True
        return {"state": state, "stream": stream,
                "source": "U1 SDK shared-memory stream with device raw-topic fallback"}

    def _publish_mic_frame(self, payload: bytes, _metadata: dict, timestamp_ns: int) -> None:
        if not self._mic_forwarding:
            return
        if not payload or len(payload) % 2:
            return
        if not hasattr(self, "_mic_source_lock"):
            self._mic_source_lock = threading.Lock()
            self._mic_source = None
        with self._mic_source_lock:
            if self._mic_source is None:
                self._mic_source = "sdk"
                U1Nodes._cancel_mic_source_timer_locked(self)
            if self._mic_source != "sdk":
                return
        chunk = self.AudioChunk()
        chunk.format = AUDIO_FORMAT
        chunk.data = list(payload)
        chunk.header = self._audio_header()
        chunk.header.stamp.sec = timestamp_ns // 1_000_000_000
        chunk.header.stamp.nanosec = timestamp_ns % 1_000_000_000
        self._mic_publisher.publish(chunk)
        self._mic_frames += 1
        self._mic_frame_event.set()

    def _mic_topic_callback(self, message) -> None:
        """Accept the device-domain raw topic when the SDK ring is unavailable."""
        if not self._mic_forwarding:
            return
        if not hasattr(self, "_mic_source_lock"):
            self._mic_source_lock = threading.Lock()
            self._mic_source = None
        with self._mic_source_lock:
            if self._mic_source == "sdk":
                return
        data = getattr(getattr(message, "data", None), "data", None)
        if data is None:
            data = getattr(message, "data", None)
        if not data:
            return
        payload = _normalize_pcm16k(message, data)
        if not payload:
            return
        with self._mic_source_lock:
            if self._mic_source is None:
                self._mic_pending_topic = (payload, getattr(message, "header", None))
                return
            if self._mic_source != "topic":
                return
        self._publish_topic_mic_frame(payload, getattr(message, "header", None))

    def _publish_topic_mic_frame(self, payload: bytes, header: Any = None) -> None:
        if not self._mic_forwarding:
            return
        chunk = self.AudioChunk()
        chunk.format = AUDIO_FORMAT
        chunk.data = list(payload)
        chunk.header = header if header is not None else self._audio_header()
        self._mic_publisher.publish(chunk)
        self._mic_frames += 1
        self._mic_frame_event.set()

    def _start_mic_source_timer(self) -> None:
        with self._mic_source_lock:
            self._cancel_mic_source_timer_locked()
            if self._mic_source is not None or not self._mic_forwarding:
                return
            timer = threading.Timer(
                MIC_SDK_FIRST_FRAME_TIMEOUT, self._select_topic_mic_source)
            timer.daemon = True
            self._mic_source_timer = timer
            timer.start()

    def _cancel_mic_source_timer_locked(self) -> None:
        timer = getattr(self, "_mic_source_timer", None)
        self._mic_source_timer = None
        if timer is not None:
            timer.cancel()

    def _select_topic_mic_source(self) -> None:
        with self._mic_source_lock:
            self._mic_source_timer = None
            if self._mic_source is not None or not self._mic_forwarding:
                return
            self._mic_source = "topic"
            pending = getattr(self, "_mic_pending_topic", None)
            self._mic_pending_topic = None
        if pending is not None:
            self._publish_topic_mic_frame(*pending)

    def wait_for_mic_frame(self, timeout: float) -> bool:
        if self._mic_frame_event.wait(timeout):
            return True
        reader_error = getattr(self._mic_reader, "_error", "") if self._mic_reader else ""
        if reader_error:
            raise RuntimeError(reader_error)
        return False

    def stop_mic_reader(self) -> None:
        self._mic_forwarding = False
        if self._mic_reader:
            self._mic_reader.stop()
            self._mic_reader = None
        self._mic_stream = {}
        if not hasattr(self, "_mic_source_lock"):
            self._mic_source_lock = threading.Lock()
        with self._mic_source_lock:
            self._cancel_mic_source_timer_locked()
            self._mic_source = None
            self._mic_pending_topic = None

    def set_event_enabled(self, name: str, enabled: bool) -> None:
        self._event_forwarding[name] = enabled

    def add_playback_listener(self, listener) -> None:
        self._playback_listeners.append(listener)

    def string_call(self, name: str, params: dict, *, timeout: float = SERVICE_TIMEOUT) -> dict:
        from robo_sdk.srv import StringCall
        request = StringCall.Request()
        request.params = json.dumps(params, ensure_ascii=False, separators=(",", ":"))
        return _decode_vendor_result(self.call(name, request, timeout=timeout))

    def play_motion(self, motion_type: int, motion_name: str, legacy_action: str | None = None) -> dict:
        """Play a declared motion through the deployed SDK StringCall API."""
        del motion_type, motion_name
        if not legacy_action:
            raise ValueError("U1 Pro motion requires a vendor action id")
        return self.string_call("play_action", {"action": str(legacy_action)})

    def motion_catalog(self, *, quiet: bool = False) -> dict[str, dict[str, Any]]:
        """Read the firmware motion catalog; return an empty map on failure."""
        try:
            response = self.string_call("motion_list", {})
            data = _unwrap_result(response)
            entries = data.get("motion_info_list", [])
            catalog = {}
            for item in entries if isinstance(entries, list) else []:
                if not isinstance(item, dict):
                    continue
                motion_id = str(item.get("motion_id", "")).strip()
                if motion_id:
                    catalog[motion_id] = item
            return catalog
        except Exception as exc:
            if not quiet:
                print(f"[U1 init] motion catalog unavailable: {str(exc)[:160]}", flush=True)
            return {}

    def trigger_call(self, name: str, *, timeout: float = SERVICE_TIMEOUT) -> dict:
        from std_srvs.srv import Trigger
        response = self.call(name, Trigger.Request(), timeout=timeout)
        message = getattr(response, "message", "")
        if isinstance(message, str) and message:
            try:
                value = json.loads(message)
                if getattr(response, "success", True) is False and isinstance(value, dict):
                    value.setdefault("success", False)
                return value
            except json.JSONDecodeError:
                pass
        if isinstance(response, dict):
            return response
        return {"success": bool(getattr(response, "success", False)), "message": message}

    def open_video(self) -> dict:
        with self._video_lock:
            if self._video_users:
                self._video_users += 1
                return {"state": {"state": "OPEN"}, "stream": dict(self._video_stream),
                        "users": self._video_users}
            opened = self.trigger_call("video_open")
            if _vendor_request_failed(opened):
                raise RuntimeError("U1 Pro video stream open was rejected")
            try:
                state = self.trigger_call("video_state")
                if _vendor_request_failed(state):
                    raise RuntimeError("U1 Pro video stream state request was rejected")
                stream = _stream_config(opened, state)
                if not all(stream.get(key) for key in ("path", "frame_payload_size", "max_frames")):
                    raise RuntimeError("U1 Pro video stream state did not provide shared-memory configuration")
                if str(stream.get("state", "OPEN")).upper() == "CLOSED":
                    raise RuntimeError("U1 Pro video stream remained closed after open_stream")
            except Exception:
                try:
                    self.trigger_call("video_close")
                except Exception:
                    pass
                raise
            self._video_stream = stream
            self._video_users = 1
            return {"open": opened, "state": state, "stream": dict(stream), "users": 1}

    def close_video(self) -> dict:
        with self._video_lock:
            if not self._video_users:
                return {"state": "closed", "users": 0}
            self._video_users -= 1
            if self._video_users:
                return {"state": "open", "users": self._video_users}
            try:
                result = self.trigger_call("video_close")
            except Exception:
                self._video_users = 0
                self._video_stream = {}
                raise
            self._video_stream = {}
            if _vendor_request_failed(result):
                raise RuntimeError("U1 Pro video stream close was rejected")
            return {"state": "closed", "users": 0, "vendor": result}

    def set_system_enabled(self, name: str, enabled: bool) -> dict:
        requested = bool(enabled)
        response = self.string_call(name, {"enabled": requested})
        if _vendor_request_failed(response):
            raise RuntimeError(f"U1 Pro {name} request failed: {response.get('code', 'unknown error')}")
        state_name = name.replace("set_", "") + "_state"
        state = self.get_system_enabled(state_name)
        # Some adapter builds report a false ROS Trigger transport status
        # while the JSON business envelope is successful. Prefer the
        # business payload when it contains the authoritative enabled field.
        actual = U1Nodes._system_enabled_value(state)
        if actual is None:
            raise RuntimeError(f"U1 Pro {name} state readback failed")
        if actual is not requested:
            raise RuntimeError(f"U1 Pro {name} state mismatch: requested {requested}, got {actual!r}")
        return {"ok": True, "requested": requested, "enabled": actual, "state": state}

    @staticmethod
    def _system_enabled_value(state: Any) -> bool | None:
        payload = _unwrap_result(state)
        actual = payload.get("enabled") if isinstance(payload, dict) else None
        if actual is None and isinstance(state, dict):
            data = state.get("data")
            if isinstance(data, dict):
                actual = data.get("enabled")
        return actual if isinstance(actual, bool) else None

    def get_system_enabled(self, name: str) -> dict:
        return self.trigger_call(name)

    def close_speaker_subscription(self) -> None:
        self._speaker_forwarding = False
        self._speaker_last_frame_at = float("-inf")
        self._speaker_playing_until = float("-inf")
        if self._speaker_subscription is not None:
            self.core.destroy_subscription(self._speaker_subscription)
            self._speaker_subscription = None
        if self._speaker_enabled:
            try:
                self._set_speaker_enabled(False)
            except Exception as exc:
                print(f"[U1 speaker] disable failed: {str(exc)[:160]}", flush=True)
        self._speaker_enabled = False
        self._stop_pulse_output()

    def _start_pulse_output(self) -> bool:
        paplay = shutil.which("paplay")
        if not paplay:
            return False
        server = str(
            os.environ.get("PULSE_SERVER")
            or self.config.get("speaker_pulse_server")
            or PULSE_SERVER_DEFAULT
        )
        env = os.environ.copy()
        env["PULSE_SERVER"] = server
        try:
            process = subprocess.Popen(
                [paplay, "--raw", "--format=s16le", "--rate=16000", "--channels=1",
                 "--latency-msec=80", "--process-time-msec=40", "--server", server],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                env=env,
            )
        except OSError as exc:
            print(f"[U1 speaker] PulseAudio start failed: {str(exc)[:160]}", flush=True)
            return False
        if process.poll() is not None:
            return False
        self._speaker_process = process
        self._speaker_audio_queue = queue.Queue(maxsize=SPEAKER_QUEUE_DEPTH)
        self._speaker_playback_error = ""
        self._speaker_writer_stop = threading.Event()
        self._speaker_writer_last_progress = time.monotonic()
        self._speaker_audio_thread = threading.Thread(
            target=self._pulse_writer, daemon=True, name="u1-speaker-pulse")
        self._speaker_audio_thread.start()
        return True

    def _pulse_writer(self) -> None:
        process = self._speaker_process
        if process is None or process.stdin is None:
            U1Nodes._mark_pulse_failed(self, "paplay process or stdin is unavailable")
            return
        pending_until = time.monotonic()
        stop_event = self._speaker_writer_stop
        while True:
            payload = self._speaker_audio_queue.get()
            if payload is None:
                break
            return_code = process.poll()
            if return_code is not None:
                U1Nodes._mark_pulse_failed(self, f"paplay exited with status {return_code}")
                break
            now = time.monotonic()
            duration = len(payload) / (16_000 * 2)
            # Keep no more than the configured lead inside paplay/PulseAudio.
            # Input bursts are paced here; PCM blocks are never discarded.
            write_at = max(pending_until, now) + duration - (SPEAKER_PULSE_MAX_LEAD_MS / 1000)
            delay = write_at - now
            if delay > 0 and stop_event.wait(delay):
                break
            if stop_event.is_set():
                break
            try:
                process.stdin.write(payload)
                process.stdin.flush()
            except (BrokenPipeError, OSError) as exc:
                U1Nodes._mark_pulse_failed(self, f"paplay write failed: {str(exc)[:120]}")
                break
            self._speaker_writer_last_progress = time.monotonic()
            pending_until = max(pending_until, time.monotonic()) + duration
            self._speaker_playing_until = pending_until

    def speaker_is_active(self, now: float | None = None) -> bool:
        """Report whether live perception PCM audio is currently queued or playing."""
        if not getattr(self, "_speaker_forwarding", False):
            return False
        audio_queue = getattr(self, "_speaker_audio_queue", None)
        if audio_queue is not None and not audio_queue.empty():
            return True
        current = time.monotonic() if now is None else now
        playing_until = float(getattr(self, "_speaker_playing_until", float("-inf")))
        if current < playing_until:
            return True
        last_frame = float(getattr(self, "_speaker_last_frame_at", float("-inf")))
        return (current - last_frame) < SPEAKER_ACTIVE_WINDOW_S

    @staticmethod
    def _mark_pulse_failed(nodes, error: str) -> None:
        nodes._speaker_playback_error = str(error)[:160]
        nodes._speaker_forwarding = False
        nodes._speaker_last_frame_at = float("-inf")
        nodes._speaker_playing_until = float("-inf")

    def _stop_pulse_output(self) -> None:
        self._speaker_playing_until = float("-inf")
        process = self._speaker_process
        self._speaker_process = None
        if process is None:
            return
        self._speaker_writer_stop.set()
        while True:
            try:
                self._speaker_audio_queue.get_nowait()
            except queue.Empty:
                break
        try:
            self._speaker_audio_queue.put_nowait(None)
        except queue.Full:
            pass
        if self._speaker_audio_thread is not None:
            self._speaker_audio_thread.join(timeout=1.0)
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.kill()
        self._speaker_audio_thread = None

    def connect_speaker(self, input_topic: str) -> dict:
        self.close_speaker_subscription()
        self._speaker_uuid = f"u1-{uuid.uuid4().hex}"
        self._speaker_frames = 0
        self._speaker_audio_blocks_dropped = 0
        self._speaker_use_pulse = self._start_pulse_output()
        output_enabled = self._speaker_use_pulse
        enable_error = None
        if not self._speaker_use_pulse:
            try:
                self._set_speaker_enabled(True)
                output_enabled = True
            except Exception as exc:
                self._speaker_forwarding = False
                self._speaker_playback_error = (
                    "no verified output path: PulseAudio unavailable and "
                    f"EnableAudioOut failed: {str(exc)[:128]}"
                )
                raise RuntimeError(f"U1 Pro speaker unavailable: {self._speaker_playback_error}") from exc
        self._speaker_subscription = self.core.create_subscription(
            self.AudioChunk, input_topic, self._speaker_callback, self._speaker_qos)
        self._speaker_forwarding = True
        result = {"state": "running", "input_topic": input_topic, "robot_topic": SPEAKER_TOPIC,
                  "output_enabled": output_enabled, "pulse_output": self._speaker_use_pulse}
        if self._speaker_use_pulse:
            result["message"] = "playing through PulseAudio"
        return result

    def _set_speaker_enabled(self, enabled: bool) -> dict:
        request = self._speaker_enable_request_type()
        request.header = self._audio_header()
        try:
            request.header.stamp = self.audio_device.get_clock().now().to_msg()
        except Exception:
            pass
        request.enable = bool(enabled)
        request.info = self._audio_info()
        request.mode = 0
        request.gain = 1.0
        if not self._speaker_enable_client.wait_for_service(timeout_sec=AUDIO_ENABLE_TIMEOUT):
            raise RuntimeError(f"service unavailable: {self._speaker_enable_client.srv_name}")
        future = self._speaker_enable_client.call_async(request)
        deadline = time.monotonic() + AUDIO_ENABLE_TIMEOUT
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise TimeoutError(f"service timeout: {self._speaker_enable_client.srv_name}")
        response = future.result()
        code = getattr(response, "code", 0)
        if code not in (None, 0, "0", "OK"):
            raise RuntimeError(f"U1 Pro speaker output request failed: {code}")
        self._speaker_enabled = bool(enabled)
        return {"state": "running" if enabled else "idle", "code": code}

    def _audio_info(self):
        info = self.AudioInfo()
        info.uuid = self._speaker_uuid or f"u1-{uuid.uuid4().hex}"
        # The U1 audio adapter consumes stereo S16LE, even though Agent Core's
        # shared audio contract is mono.
        info.channels = 2
        info.sample_rate = 16000
        info.sample_format = "S16LE"
        return info

    @staticmethod
    def _audio_header():
        from std_msgs.msg import Header
        return Header()

    def _speaker_callback(self, message) -> None:
        if not self._speaker_forwarding:
            return
        if getattr(message, "format", "") != AUDIO_FORMAT:
            return
        raw = bytes(message.data)
        if len(raw) % 2:
            return
        if getattr(self, "_speaker_use_pulse", False):
            for offset in range(0, len(raw), SPEAKER_BLOCK_BYTES):
                U1Nodes._enqueue_speaker_block(self, raw[offset:offset + SPEAKER_BLOCK_BYTES])
        else:
            stereo = bytearray(len(raw) * 2)
            for offset in range(0, len(raw), 2):
                sample = raw[offset:offset + 2]
                out = offset * 2
                stereo[out:out + 2] = sample
                stereo[out + 2:out + 4] = sample
            output = self.AudioOutData()
            output.header = message.header
            output.uuid = self._speaker_uuid
            output.data.data = list(stereo)
            self._speaker_publisher.publish(output)
        if raw:
            self._speaker_last_frame_at = time.monotonic()
        self._speaker_frames += 1

    @staticmethod
    def _enqueue_speaker_block(nodes, payload: bytes) -> None:
        audio_queue = nodes._speaker_audio_queue
        while nodes._speaker_forwarding:
            process = getattr(nodes, "_speaker_process", None)
            writer = getattr(nodes, "_speaker_audio_thread", None)
            if process is None or process.poll() is not None or writer is None or not writer.is_alive():
                return_code = process.poll() if process is not None else "unavailable"
                nodes._speaker_audio_blocks_dropped += 1
                U1Nodes._mark_pulse_failed(nodes, f"speaker playback unavailable (status {return_code})")
                return
            try:
                audio_queue.put(payload, timeout=0.1)
                return
            except queue.Full:
                last_progress = getattr(nodes, "_speaker_writer_last_progress", time.monotonic())
                if time.monotonic() - last_progress > SPEAKER_WRITER_STALL_TIMEOUT:
                    nodes._speaker_audio_blocks_dropped += 1
                    U1Nodes._mark_pulse_failed(
                        nodes, "speaker playback writer stopped making progress")
                    return
                continue

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self.set_mic_enabled(False)
        except Exception:
            self.stop_mic_reader()
        self._event_forwarding.clear()
        self.close_speaker_subscription()
        if self._mic_subscription is not None:
            self.audio_device.destroy_subscription(self._mic_subscription)
            self._mic_subscription = None
        if self._video_users:
            try:
                self.trigger_call("video_close")
            except Exception:
                pass
            self._video_users = 0
            self._video_stream = {}
        self._audio_executor.remove_node(self.audio_device)
        self._audio_executor.shutdown()
        self.audio_device.destroy_node()
        if self._rclpy.ok(context=self._audio_context):
            self._rclpy.shutdown(context=self._audio_context)
        self._audio_thread.join(timeout=1.0)
        self._executor_robot.remove_node(self.robot)
        self._executor_core.remove_node(self.core)
        self.robot.destroy_node()
        self.core.destroy_node()


class MicPlugin:
    PREFIX = "mic"

    def __init__(self, nodes: U1Nodes):
        self.nodes = nodes
        self.running = False
        self._enable_requested = False

    def get_tool(self):
        return tool(self.PREFIX, "sensor", "U1 Pro 麦克风阵列：输出 16 kHz 单声道 PCM 音频流，可供语音识别使用。", _sensor_schema(), topic_out=[{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}])

    def start(self):
        if self.running:
            return {"state": "running", "topic_out": [{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}]}
        self._enable_requested = True
        microphone_enabled = False
        try:
            self.nodes.set_mic_enabled(True)
            microphone_enabled = True
            if not self.nodes.wait_for_mic_frame(2.0):
                raise TimeoutError(f"no PCM frames received from {MIC_TOPIC}")
        except Exception as exc:
            message = f"U1 Pro microphone unavailable: {str(exc)[:256]}"
            if microphone_enabled:
                try:
                    self.nodes.set_mic_enabled(False)
                except Exception as cleanup_exc:
                    message += f"; microphone disable failed: {str(cleanup_exc)[:192]}"
                else:
                    self._enable_requested = False
            else:
                self._enable_requested = False
            self.running = False
            return {"state": "error", "message": message, "topic_out": [{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}]}
        else:
            self.running = True
            return {"state": "running", "topic_out": [{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}]}

    def stop(self):
        if not self._enable_requested:
            self.running = False
            return {"state": "idle"}
        try:
            self.nodes.set_mic_enabled(False)
        except Exception as exc:
            self.running = False
            return {"state": "error", "message": f"microphone disable failed: {str(exc)[:192]}"}
        self._enable_requested = False
        self.running = False
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action not in {"start", "stop", "info"}:
            return None
        if action == "start":
            return self.start()
        elif action == "stop":
            result = self.stop()
            result["topic_out"] = [{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}]
            return result
        return {"state": "running" if self.running else "idle", "topic_out": [{"topic": self.nodes.mic_topic, "format": "audio/pcm-16k"}]}


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, nodes: U1Nodes):
        self.nodes = nodes
        self.running = False
        self.input_topic = ""

    def get_tool(self):
        actions = {
            "start": (["input_topic"], "播放已连接的 PCM 音频流。"),
            "stop": ([], "停止播放已连接的音频流。"),
            "info": ([], "读取扬声器连接状态。"),
        }
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False, "description": "U1 Pro 扬声器音频输出。连接 audio/pcm-16k 输入流后尝试播放。", "inputSchema": action_schema(actions, {"input_topic": {"type": "string", "description": "已连接的 audio/pcm-16k 输入话题，通常由 Agent Core 的流连接提供。"}}), "topic_in": [{"format": "audio/pcm-16k"}]}

    def start(self):
        # The input topic is supplied by Agent Core when the stream is connected;
        # there is nothing to subscribe to during bundle startup.
        self.nodes.close_speaker_subscription()
        self.running = False
        self.input_topic = ""
        return {"state": "ready"}

    def stop(self):
        self.nodes.close_speaker_subscription()
        self.running = False
        self.input_topic = ""

    def dispatch(self, action, args):
        if action == "start":
            topic = str(args.get("input_topic", "")).strip()
            if not topic:
                return {"state": "waiting_for_input", "message": "Connect an audio/pcm-16k output stream to speaker before starting playback."}
            self.input_topic = topic
            result = self.nodes.connect_speaker(topic)
            self.running = True
            return result
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            audio_queue = getattr(self.nodes, "_speaker_audio_queue", None)
            queued_bytes = 0
            if audio_queue is not None:
                with audio_queue.mutex:
                    queued_bytes = sum(
                        len(item) for item in list(audio_queue.queue) if item is not None)
            process = getattr(self.nodes, "_speaker_process", None)
            process_alive = bool(process and process.poll() is None)
            writer = getattr(self.nodes, "_speaker_audio_thread", None)
            writer_alive = bool(writer and writer.is_alive())
            playback_error = getattr(self.nodes, "_speaker_playback_error", "")
            if self.running and getattr(self.nodes, "_speaker_use_pulse", False):
                if not process_alive:
                    playback_error = playback_error or "PulseAudio playback process is not running"
                elif not writer_alive:
                    playback_error = playback_error or "PulseAudio playback writer is not running"
            state = "error" if self.running and playback_error else "running" if self.running else "idle"
            return {"state": state, "input_topic": self.input_topic,
                    "frames_received": self.nodes._speaker_frames,
                    "audio_blocks_dropped": getattr(self.nodes, "_speaker_audio_blocks_dropped", 0),
                    "queued_frames": getattr(getattr(self.nodes, "_speaker_audio_queue", None), "qsize", lambda: 0)(),
                    "queued_audio_ms": round(queued_bytes / 32, 1),
                    "pulse_output": bool(getattr(self.nodes, "_speaker_use_pulse", False)),
                    "playback_process_alive": process_alive,
                    "playback_writer_alive": writer_alive,
                    "playback_error": playback_error}
        return None


class AudioPlugin:
    PREFIX = "tts"

    def __init__(self, nodes: U1Nodes, *, clock=time.monotonic):
        self.nodes = nodes
        self._clock = clock
        self.running = False
        # `_rpc_lock` serializes mutations and service calls on the vendor's
        # single global action controller (`play_action`, `play_text`, `interrupt`).
        # Holding it across `string_call`/`trigger_call` can block sibling cards for
        # up to `2 * SERVICE_TIMEOUT` (20 s worst case across separate discovery and
        # reply waits in `U1Nodes.call`; `x-hooks` lock waits are bounded to
        # `HOOK_RPC_LOCK_TIMEOUT_S` and each RPC phase to `HOOK_RPC_TIMEOUT_S`), which
        # is the necessary trade-off because U1 Pro exposes only a single global
        # `interrupt` RPC. Leaf `_lock` protects in-memory `_active` state without ever
        # waiting on ROS RPCs so subscription callbacks return immediately.
        self._rpc_lock = threading.Lock()
        self._lock = threading.Lock()
        self._active: dict | None = None
        self._recent_results: OrderedDict[str, dict] = OrderedDict()
        self._deferred_acp: OrderedDict[str, tuple[tuple[Any, ...], threading.Timer | None]] = OrderedDict()
        self._last_manual_at: float = float("-inf")
        self._completion_listeners = []
        self.nodes.add_playback_listener(self._on_playback_state)

    def add_completion_listener(self, listener) -> None:
        self._completion_listeners.append(listener)

    def _notify_completion_listeners(self, active: dict, success: bool, data: dict) -> None:
        for listener in list(self._completion_listeners):
            try:
                listener(active, success, data)
            except Exception as exc:
                print(f"[U1 playback] completion listener failed: {str(exc)[:160]}", flush=True)

    def cancel_auto(self, expected_vendor_uuid: str | None = None) -> dict:
        return self.stop_owned(
            "face_play",
            auto_only=True,
            expected_vendor_uuid=expected_vendor_uuid,
        )

    def is_manual_busy(self) -> bool:
        with self._lock:
            return bool(self._active and not self._active.get("auto"))

    def last_manual_at(self) -> float:
        with self._lock:
            return self._last_manual_at

    def active_snapshot(self) -> dict | None:
        with self._lock:
            if not self._active:
                return None
            return {
                k: v for k, v in self._active.items()
                if k not in ("dispatching", "follow_up", "pending_step")
            }

    def is_speech_playing(self, now: float | None = None) -> bool:
        current = self._clock() if now is None else now
        with self._lock:
            if self._active and self._active.get("kind") == "play_text":
                return True
        checker = getattr(self.nodes, "speaker_is_active", None)
        return bool(checker(current)) if callable(checker) else False

    def active_auto(self, now: float | None = None) -> dict | None:
        current = self._clock() if now is None else now
        with self._lock:
            active = self._active
            if not active or not active.get("auto"):
                return None
            started_at = float(active.get("started_at", current))
            if current - started_at > u1_face_play.AUTO_STALE_TIMEOUT_SEC:
                return None
            return dict(active)

    def get_tool(self):
        actions = {
            "start": ([], "启动 U1 Pro 文本转语音卡片。"),
            "speak": (["text"], "将文本转换为语音并通过 U1 Pro 播放。",),
            "interrupt": ([], "立即打断当前 TTS 播放。"),
            "stop": ([], "打断当前 TTS 播放。"),
            "info": ([], "读取 TTS 就绪状态和当前播放任务。"),
        }
        properties = {
            "text": {"type": "string", "minLength": 1, "description": "要播放的文本。"},
            "action_id": {"type": "string", "description": "可选的调用关联 ID；未提供时自动生成 UUID。"},
        }
        schema = action_schema(actions, properties)
        schema["x-completion"] = {"actions": ["speak"], "timeout": 120}
        schema["x-resource"] = VENDOR_ACTION_RESOURCE
        return tool(self.PREFIX, "actuator", "U1 Pro 文本转语音输出。提交文本即可播报；stop/interrupt 仅中断本卡的播报而不干扰 expression/head/face_play 动作。", schema)

    def start(self):
        self.running = True
        return {"state": "ready"}

    def stop(self):
        with self._lock:
            self.running = False
        stopped = self.stop_owned(self.PREFIX)
        if stopped.get("state") in ("error", "busy"):
            return stopped
        result: dict[str, Any] = {"state": "idle"}
        if "interrupt" in stopped:
            result["interrupt"] = stopped["interrupt"]
        if "interrupt_error" in stopped:
            result["interrupt_error"] = stopped["interrupt_error"]
        if "reason" in stopped:
            result["reason"] = stopped["reason"]
        return result

    def _interrupt_active(self, active: dict, *, rpc_timeout: float | None = None) -> tuple[dict, bool]:
        """Interrupt under the RPC lock and leave the action tracked on failure."""
        if rpc_timeout is not None:
            response = self.nodes.trigger_call("interrupt", timeout=rpc_timeout)
        else:
            response = self.nodes.trigger_call("interrupt")
        if _vendor_request_failed(response):
            raise RuntimeError(str(response.get("message") or "U1 Pro rejected interrupt"))
        with self._lock:
            if self._active is not active:
                return response, False
            self._active = None
        return response, True

    def stop_owned(
        self,
        tool_name: str,
        *,
        auto_only: bool = False,
        expected_vendor_uuid: str | None = None,
    ) -> dict:
        """Interrupt active playback only if owned by *tool_name* (sibling-safe)."""
        timeout_s = HOOK_RPC_LOCK_TIMEOUT_S if auto_only else STOP_RPC_LOCK_TIMEOUT_S
        if not self._rpc_lock.acquire(timeout=timeout_s):
            return {"state": "busy", "interrupted": False, "reason": "rpc_busy"}
        try:
            with self._lock:
                active = self._active
                if not active or active.get("tool_name") != tool_name:
                    return {"state": "idle", "interrupted": False}
                if auto_only and not active.get("auto"):
                    return {"state": "busy", "interrupted": False, "reason": "vendor_action_busy"}
                if expected_vendor_uuid is not None and active.get("vendor_uuid") != expected_vendor_uuid:
                    return {"state": "idle", "interrupted": False}
                if active.get("pending_step"):
                    self._active = None
                    response, cancelled = {"success": True}, True
                else:
                    response, cancelled = None, None
            if cancelled is None:
                try:
                    response, cancelled = self._interrupt_active(
                        active,
                        rpc_timeout=HOOK_RPC_TIMEOUT_S if auto_only else None,
                    )
                except Exception as exc:
                    return {"state": "error", "interrupted": False, "interrupt_error": str(exc)}
        finally:
            self._rpc_lock.release()
        if not cancelled:
            return {"state": "idle", "interrupted": False}
        if not active.get("auto"):
            _acp_notify(
                active["action_id"],
                "cancelled",
                {"state": "cancelled", "action_id": active["action_id"]},
                active["tool_name"],
            )
        self._notify_completion_listeners(active, False, {"state_name": "CANCELLED"})
        return {"state": "idle", "interrupted": True, "interrupt": response}

    def play_auto(
        self,
        expression_name: str,
        legacy_action: str,
        hook: str,
        *,
        preempt: bool = False,
        abort_if=None,
    ) -> dict:
        """Queue a non-ACP background `x-hooks` expression without blocking manual tools."""
        preempted = None
        settled_early = None
        early_result: dict | None = None
        rpc_failed_reason: str | None = None
        final_uuid = ""
        if not self._rpc_lock.acquire(timeout=HOOK_RPC_LOCK_TIMEOUT_S):
            return {"accepted": False, "reason": "rpc_busy"}
        try:
            if abort_if is not None and abort_if():
                return {"accepted": False, "reason": "superseded"}
            now = self._clock()
            with self._lock:
                active = self._active
                if active is not None:
                    if not active.get("auto"):
                        return {"accepted": False, "reason": "vendor_action_busy"}
                    age = now - float(active.get("started_at", now))
                    if not preempt and age < u1_face_play.AUTO_STALE_TIMEOUT_SEC:
                        return {"accepted": False, "reason": "auto_action_active"}
            if active is not None:
                try:
                    _, interrupted = self._interrupt_active(active, rpc_timeout=HOOK_RPC_TIMEOUT_S)
                except Exception as exc:
                    return {"accepted": False, "reason": f"interrupt_failed: {str(exc)[:160]}"}
                if interrupted:
                    preempted = active
            with self._lock:
                vendor_uuid = str(uuid.uuid4())
                action_id = f"auto_{hook}_{vendor_uuid[:8]}"
                vendor_payload = {"action": str(legacy_action), "uuid": vendor_uuid}
                self._active = {
                    "action_id": action_id,
                    "vendor_uuid": vendor_uuid,
                    "kind": "play_action",
                    "tool_name": "face_play",
                    "auto": True,
                    "hook": hook,
                    "expression": expression_name,
                    "started_at": self._clock(),
                }
            try:
                result = self.nodes.string_call("play_action", vendor_payload, timeout=HOOK_RPC_TIMEOUT_S)
            except Exception as exc:
                with self._lock:
                    if self._active and self._active["action_id"] == action_id:
                        self._active = None
                rpc_failed_reason = f"rpc_failed: {str(exc)[:160]}"
                result = None
            else:
                if _vendor_request_failed(result):
                    with self._lock:
                        if self._active and self._active["action_id"] == action_id:
                            self._active = None
                    message = str(result.get("message") or result.get("error") or "vendor_rejected")
                    rpc_failed_reason = message[:160]
                else:
                    returned_uuid = _vendor_action_uuid(result)
                    final_uuid = returned_uuid or vendor_uuid
                    with self._lock:
                        early_result = self._recent_results.pop(final_uuid, None)
                        if self._active and self._active["action_id"] == action_id:
                            if returned_uuid:
                                self._active["vendor_uuid"] = returned_uuid
                            if early_result is not None:
                                settled_early = self._active
                                self._active = None
        finally:
            self._rpc_lock.release()
        if preempted is not None:
            self._notify_completion_listeners(preempted, False, {"state_name": "PREEMPTED"})
        if settled_early is not None and early_result is not None:
            self._finish_active_action(settled_early, early_result)
        if rpc_failed_reason is not None:
            return {"accepted": False, "reason": rpc_failed_reason}
        print(
            f"[face_play] auto hook={hook} expression={expression_name} motion={legacy_action} preempt={bool(preempted)}",
            flush=True,
        )
        return {"accepted": True, "action_id": action_id, "vendor_uuid": final_uuid, "request": result}

    def queue_action(
        self,
        kind: str,
        payload: dict,
        action_id: str,
        tool_name: str = "audio",
        *,
        hold_manual: bool = True,
        follow_up: list[tuple[str, dict]] | None = None,
    ) -> dict:
        preempted_auto = None
        settled_early = None
        early_result: dict | None = None
        discarded_deferred: tuple[tuple[Any, ...], threading.Timer | None] | None = None
        rpc_exc: Exception | None = None
        vendor_failed_msg: str | None = None
        result = None
        queued_follow_up = [(str(k), dict(p)) for k, p in (follow_up or ())]
        if not self._rpc_lock.acquire(timeout=STOP_RPC_LOCK_TIMEOUT_S):
            return {
                "state": "error",
                "message": "U1 Pro action queue is busy (rpc_busy)",
                "action_id": action_id,
            }
        try:
            with self._lock:
                active = self._active
                if active is not None and not active.get("auto"):
                    return {"state": "error", "message": "another U1 Pro audio action is active", "action_id": active["action_id"]}
            if active is not None:
                try:
                    _, interrupted = self._interrupt_active(active)
                except Exception as exc:
                    return {"state": "error", "message": f"U1 Pro interrupt failed: {str(exc)[:160]}", "action_id": action_id}
                if interrupted:
                    preempted_auto = active
            with self._lock:
                now = self._clock()
                vendor_uuid = str(uuid.uuid4())
                vendor_payload = dict(payload)
                vendor_payload["uuid"] = vendor_uuid
                # Manual face/head motions arm `manual_hold_sec` so automatic hooks
                # do not overwrite an intentional gesture; native `tts.speak` yields
                # naturally via `is_manual_busy()` while playing, without blocking
                # subsequent turns' `on_thinking` / `on_idle` / `on_error` hooks.
                if hold_manual:
                    self._last_manual_at = now
                active_record = {
                    "action_id": action_id,
                    "vendor_uuid": vendor_uuid,
                    "kind": kind,
                    "tool_name": tool_name,
                    "auto": False,
                    "started_at": now,
                    "dispatching": True,
                    "pending_step": False,
                    "follow_up": queued_follow_up,
                }
                self._active = active_record
            try:
                result = self.nodes.string_call(kind, vendor_payload)
            except Exception as exc:
                with self._lock:
                    if self._active is active_record:
                        self._active = None
                    discarded_deferred = self._deferred_acp.pop(action_id, None)
                rpc_exc = exc
            else:
                # Some vendor services report rejection in their normal response
                # envelope instead of raising. Do not leave the action barrier active
                # when that happens, because no matching playback event may follow.
                if _vendor_request_failed(result):
                    with self._lock:
                        if self._active is active_record:
                            self._active = None
                        discarded_deferred = self._deferred_acp.pop(action_id, None)
                    vendor_failed_msg = str(result.get("message") or result.get("error") or "vendor rejected the request")
                else:
                    returned_uuid = _vendor_action_uuid(result)
                    final_uuid = returned_uuid or vendor_uuid
                    with self._lock:
                        early_result = self._recent_results.pop(final_uuid, None)
                        if self._active is active_record:
                            if returned_uuid:
                                active_record["vendor_uuid"] = returned_uuid
                            if early_result is not None:
                                settled_early = active_record
                                self._active = None
                            else:
                                active_record["dispatching"] = False
        finally:
            self._rpc_lock.release()
        if discarded_deferred is not None and discarded_deferred[1] is not None:
            discarded_deferred[1].cancel()
        if preempted_auto is not None:
            self._notify_completion_listeners(preempted_auto, False, {"state_name": "PREEMPTED"})
        if settled_early is not None and early_result is not None:
            self._settle_or_advance_action(settled_early, early_result)
        if rpc_exc is not None:
            _acp_notify(action_id, "error", {"state": "error", "message": str(rpc_exc)}, tool_name)
            raise rpc_exc
        if vendor_failed_msg is not None:
            error = {"state": "error", "message": vendor_failed_msg[:512], "action_id": action_id}
            _acp_notify(action_id, "error", error, tool_name)
            raise RuntimeError(vendor_failed_msg)
        return {"state": "queued", "action_id": _U1ActionId(action_id), "request": result}

    def _run_follow_up_step(self, placeholder: dict, kind: str, payload: dict) -> None:
        """Dispatch the next step of a multi-step combo off the ROS callback thread."""
        settled_early = None
        early_result: dict | None = None
        err_msg: str | None = None
        if not self._rpc_lock.acquire(timeout=STOP_RPC_LOCK_TIMEOUT_S):
            with self._lock:
                if self._active is not placeholder:
                    return
                self._active = None
            self._finish_active_action(
                placeholder,
                {
                    "success": False,
                    "state_name": "FAILED",
                    "message": "U1 Pro action queue is busy (rpc_busy)",
                },
            )
            return
        try:
            with self._lock:
                if self._active is not placeholder:
                    return
                vendor_uuid = str(uuid.uuid4())
                vendor_payload = dict(payload)
                vendor_payload["uuid"] = vendor_uuid
                placeholder["vendor_uuid"] = vendor_uuid
                placeholder["kind"] = kind
                placeholder["pending_step"] = False
                placeholder["started_at"] = self._clock()
            try:
                result = self.nodes.string_call(kind, vendor_payload)
            except Exception as exc:
                with self._lock:
                    if self._active is placeholder:
                        self._active = None
                err_msg = str(exc)
            else:
                if _vendor_request_failed(result):
                    with self._lock:
                        if self._active is placeholder:
                            self._active = None
                    err_msg = str(result.get("message") or result.get("error") or "vendor rejected follow-up step")
                else:
                    returned_uuid = _vendor_action_uuid(result)
                    final_uuid = returned_uuid or vendor_uuid
                    with self._lock:
                        early_result = self._recent_results.pop(final_uuid, None)
                        if self._active is placeholder:
                            if returned_uuid:
                                placeholder["vendor_uuid"] = returned_uuid
                            if early_result is not None:
                                settled_early = placeholder
                                self._active = None
        finally:
            self._rpc_lock.release()
        if err_msg is not None:
            self._finish_active_action(
                placeholder,
                {"success": False, "state_name": "FAILED", "message": err_msg[:256]},
            )
        elif settled_early is not None and early_result is not None:
            self._settle_or_advance_action(settled_early, early_result)

    def _settle_or_advance_action(self, active: dict, data: dict) -> None:
        state_name = str(data.get("state_name") or data.get("state") or "").upper()
        failed = state_name == "FAILED" or data.get("success") is False
        success = not failed and (data.get("success") is True or state_name == "COMPLETED")
        follow_up = list(active.get("follow_up") or ())
        if success and follow_up:
            next_kind, next_payload = follow_up[0]
            placeholder = {
                **active,
                "vendor_uuid": None,
                "dispatching": False,
                "pending_step": True,
                "follow_up": follow_up[1:],
                "started_at": self._clock(),
            }
            with self._lock:
                if self._active is None:
                    self._active = placeholder
                else:
                    placeholder = None
            if placeholder is not None:
                thread = threading.Thread(
                    target=self._run_follow_up_step,
                    args=(placeholder, next_kind, next_payload),
                    daemon=True,
                    name="u1-combo-step",
                )
                thread.start()
                return
            if not active.get("auto"):
                _acp_notify(
                    active["action_id"],
                    "cancelled",
                    {
                        "state": "cancelled",
                        "action_id": active["action_id"],
                        "reason": "combo follow-up step preempted before dispatch",
                    },
                    active["tool_name"],
                )
            self._notify_completion_listeners(
                active,
                False,
                {
                    "state_name": "CANCELLED",
                    "message": "combo follow-up step preempted before dispatch",
                },
            )
            return
        self._finish_active_action(active, data)

    def _defer_acp_notify(self, action_id: str, notify_args: tuple[Any, ...]) -> None:
        """Hold an early-settled ACP completion until the MCP reply has been sent."""
        timer = threading.Timer(
            EARLY_SETTLE_FALLBACK_S,
            self.response_sent,
            args=(action_id,),
        )
        timer.daemon = True
        evicted_list: list[tuple[tuple[Any, ...], threading.Timer | None]] = []
        with self._lock:
            old = self._deferred_acp.pop(action_id, None)
            self._deferred_acp[action_id] = (notify_args, timer)
            while len(self._deferred_acp) > 32:
                _, evicted = self._deferred_acp.popitem(last=False)
                evicted_list.append(evicted)
        if old is not None and old[1] is not None:
            old[1].cancel()
        for ev_args, ev_timer in evicted_list:
            if ev_timer is not None:
                ev_timer.cancel()
            _acp_notify(*ev_args)
        timer.start()

    def response_sent(self, action_id: str) -> None:
        """Release any early-settled ACP completion after the MCP reply is written."""
        with self._lock:
            deferred = self._deferred_acp.pop(str(action_id), None)
        if deferred is None:
            return
        notify_args, timer = deferred
        if timer is not None:
            timer.cancel()
        _acp_notify(*notify_args)

    def _finish_active_action(self, active: dict, data: dict) -> None:
        state_name = str(data.get("state_name") or data.get("state") or "").upper()
        failed = state_name == "FAILED" or data.get("success") is False
        success = not failed and (data.get("success") is True or state_name == "COMPLETED")
        status = "completed" if success else "error"
        if not active.get("auto"):
            notify_args = (
                active["action_id"],
                status,
                {
                    "state": state_name.lower() or status,
                    "action_id": active["action_id"],
                    "playback": _bounded_playback(data),
                },
                active["tool_name"],
            )
            if active.get("dispatching"):
                self._defer_acp_notify(active["action_id"], notify_args)
            else:
                _acp_notify(*notify_args)
        self._notify_completion_listeners(active, success, data)

    def _on_playback_state(self, event: dict) -> None:
        data = _event_data(event)
        if data.get("phase") != "result":
            return
        event_uuid = str(data.get("uuid") or "").strip()
        if not event_uuid:
            return
        with self._lock:
            active = self._active
            if not active or event_uuid != active["vendor_uuid"]:
                # Buffer unmatched results briefly: the firmware adapter can assign
                # its own UUID and publish `phase="result"` before `string_call` returns.
                self._recent_results[event_uuid] = dict(data)
                self._recent_results.move_to_end(event_uuid)
                while len(self._recent_results) > 32:
                    self._recent_results.popitem(last=False)
                return
            self._active = None
        self._settle_or_advance_action(active, data)

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "info":
            return {"state": "ready" if self.running else "idle", "active": self.active_snapshot()}
        if action == "speak":
            text = str(args.get("text", "")).strip()
            if not text:
                raise ValueError("tts.speak requires text")
            action_id = str(args.get("action_id") or uuid.uuid4())[:128]
            return self.queue_action("play_text", {"text": text[:4096]}, action_id, "tts", hold_manual=False)
        if action in ("interrupt", "stop"):
            return self.stop()
        return None


class EventPlugin:
    PREFIX = "event"

    def __init__(self, nodes: U1Nodes, name: str, description: str):
        self.nodes, self.name, self.description = nodes, name, description
        self.PREFIX = name
        self.running = False

    def get_tool(self):
        return tool(self.name, "sensor", self.description, _sensor_schema(), topic_out=[{"topic": f"/{self.nodes.namespace}/u1_pro/{self.name}", "format": "data/json"}])

    def start(self):
        if self.running:
            return {"state": "running"}
        self.nodes.set_event_enabled(self.name, True)
        self.running = True
        return {"state": "running"}

    def stop(self):
        if not self.running:
            return {"state": "idle"}
        self.nodes.set_event_enabled(self.name, False)
        self.running = False
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        elif action != "info":
            return None
        return {"state": "running" if self.running else "idle", "topic_out": [{"topic": f"/{self.nodes.namespace}/u1_pro/{self.name}", "format": "data/json"}]}


class EyeCameraPlugin:
    """Expose the U1 SDK video shared-memory stream as an eye-camera card."""

    def __init__(self, nodes: U1Nodes, eye: str):
        self.nodes = nodes
        self.eye = eye
        self.PREFIX = f"camera_{eye}"
        self.source_topic = f"/sensor/camera/{eye}_eye/color/raw"
        self.topic = f"/{nodes.namespace}/camera/{eye}"
        self.running = False
        self._publisher = None
        self._metadata = {}
        self._frame_ready = threading.Event()
        self._frame_condition = threading.Condition()
        self._latest_jpeg = None
        self._frame_sequence = 0
        self._frames = 0
        self._last_error = ""
        self._reader = None
        self._subscription = None
        self._video_open = False
        self._frame_queue = queue.Queue(maxsize=1)
        self._frame_worker = None
        self._frame_worker_stop = threading.Event()

    def get_tool(self):
        return tool(
            self.PREFIX, "sensor",
            f"U1 Pro {('左' if self.eye == 'left' else '右')}眼 RGB 摄像头：以 JPEG 图像流输出物理摄像头画面。",
            _sensor_schema(),
            topic_out=[{"topic": self.topic, "format": "image/jpeg"}],
        )

    def start(self):
        if self.running:
            return self._state()
        self._frame_ready.clear()
        self._frame_worker_stop.clear()
        self._frame_worker = threading.Thread(target=self._process_frames, daemon=True,
                                              name=f"u1-camera-{self.eye}")
        self._frame_worker.start()
        try:
            if self._publisher is None:
                self._publisher = self.nodes.core.create_publisher(self.nodes.CompressedImage, self.topic, 1)
            # The SDK ring is a single stream and has no eye-selection input.
            # Keep each card bound to its verified physical-eye DDS topic;
            # use ring frames only if their metadata explicitly identifies
            # this eye, so a generic stream is never mislabeled as stereo.
            camera_kwargs = {}
            camera_group = getattr(self.nodes, "_camera_callback_group", None)
            if camera_group is not None:
                camera_kwargs["callback_group"] = camera_group
            self._subscription = self.nodes.audio_device.create_subscription(
                self.nodes.Image6m, self.source_topic, self._on_frame,
                getattr(self.nodes, "_camera_qos", self.nodes._sensor_qos), **camera_kwargs)
            # Subscribe before opening the shared stream. The adapter can
            # publish the eye topics immediately after video_open returns;
            # registering first avoids losing that startup window.
            response = self.nodes.open_video()
            self._video_open = True
            stream = dict(response.get("stream") or {})
            if str(stream.get("state", "OPEN")).upper() == "CLOSED":
                raise RuntimeError("U1 Pro video stream remained closed after open_stream")
            self._metadata = self.nodes.video_metadata()
            # Use the SDK ring when it identifies a physical eye. Some
            # firmware builds publish only the eye-specific DDS topics, so a
            # ring that does not become ready is optional.
            self._reader = VideoSharedMemoryReader(
                stream, self.nodes.video_metadata, self._on_shared_frame)
            try:
                self._reader.start(timeout=0.5)
            except Exception:
                self._reader.stop()
                self._reader = None
            ready = self._frame_ready.wait(CAMERA_FRAME_TIMEOUT)
            if not ready and self.eye == "right":
                # The U1 adapter can bring up the right-eye DDS writer after
                # the shared video service has opened. Recreate only this
                # subscription once instead of relabeling another eye's data.
                self.nodes.audio_device.destroy_subscription(self._subscription)
                self._subscription = None
                self._frame_ready.clear()
                camera_kwargs = {}
                camera_group = getattr(self.nodes, "_camera_callback_group", None)
                if camera_group is not None:
                    camera_kwargs["callback_group"] = camera_group
                self._subscription = self.nodes.audio_device.create_subscription(
                    self.nodes.Image6m, self.source_topic, self._on_frame,
                    getattr(self.nodes, "_camera_qos", self.nodes._sensor_qos), **camera_kwargs)
                ready = self._frame_ready.wait(CAMERA_RIGHT_RETRY_TIMEOUT)
            if not ready:
                reader_error = getattr(self._reader, "_error", "")
                raise RuntimeError(reader_error or self._last_error or
                                   f"no valid JPEG frames received from {self.source_topic} "
                                   "or an eye-identified U1 video stream")
            self.running = True
            self._last_error = ""
        except Exception as exc:
            self._last_error = str(exc)[:256]
            if self._reader:
                self._reader.stop()
                self._reader = None
            self._stop_frame_worker()
            if self._subscription:
                self.nodes.audio_device.destroy_subscription(self._subscription)
                self._subscription = None
            if self._video_open:
                try:
                    self.nodes.close_video()
                except Exception as close_exc:
                    self._last_error = f"{self._last_error}; stream close failed: {str(close_exc)[:128]}"[:256]
                self._video_open = False
            self.running = False
        return self._state()

    def stop(self):
        if self._reader:
            self._reader.stop()
            self._reader = None
        self._stop_frame_worker()
        if self._subscription:
            self.nodes.audio_device.destroy_subscription(self._subscription)
            self._subscription = None
        if self._video_open:
            try:
                self.nodes.close_video()
            except Exception as exc:
                self._last_error = str(exc)[:256]
            else:
                self._video_open = False
        self.running = False
        return self._state()

    def _on_shared_frame(self, payload: bytes, metadata: dict, timestamp_ns: int):
        if not isinstance(metadata, dict):
            return
        labels = " ".join(str(metadata.get(key, "")) for key in (
            "eye", "camera", "camera_name", "camera_id", "frame_id", "topic", "stream"))
        labels = labels.lower()
        has_left = "left" in labels
        has_right = "right" in labels
        if has_left == has_right or (self.eye == "left") != has_left:
            return
        self._enqueue_frame(payload, metadata, timestamp_ns)

    def _enqueue_frame(self, payload: bytes, metadata: dict, timestamp_ns: int):
        """Keep only the newest frame so conversion never creates latency."""
        item = (payload, dict(metadata), timestamp_ns)
        try:
            self._frame_queue.put_nowait(item)
        except queue.Full:
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._frame_queue.put_nowait(item)
            except queue.Full:
                pass

    def _process_frames(self):
        while not self._frame_worker_stop.is_set():
            try:
                payload, metadata, timestamp_ns = self._frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            self._publish_frame(payload, metadata, timestamp_ns)

    def _stop_frame_worker(self):
        worker = self._frame_worker
        if worker is None:
            return
        self._frame_worker_stop.set()
        worker.join(timeout=1.0)
        self._frame_worker = None
        while True:
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                break

    def _publish_frame(self, payload: bytes, metadata: dict, timestamp_ns: int):
        try:
            jpeg = _jpeg_from_frame(payload, metadata)
            message = self.nodes.CompressedImage()
            from std_msgs.msg import Header
            message.header = Header()
            message.header.stamp.sec = int(timestamp_ns // 1_000_000_000)
            message.header.stamp.nanosec = int(timestamp_ns % 1_000_000_000)
            message.header.frame_id = str(metadata.get("frame_id", f"{self.eye}_eye"))
            message.format = "jpeg"
            message.data = list(jpeg)
            self._publisher.publish(message)
            self._metadata = dict(metadata)
            self._last_error = ""
            with self._frame_condition:
                self._latest_jpeg = jpeg
                self._frame_sequence += 1
                self._frames += 1
                self._frame_condition.notify_all()
            self._frame_ready.set()
        except Exception as exc:
            self._last_error = str(exc)[:256]
            with self._frame_condition:
                self._frame_condition.notify_all()

    def _on_frame(self, frame):
        """Compatibility adapter for tests and deployments exposing Image6m."""
        header = getattr(frame, "header", None)
        metadata = {"width": int(frame.width), "height": int(frame.height),
                    "step": int(frame.step), "encoding": _message_text(frame.encoding),
                    "frame_id": _message_text(getattr(header, "frame_id", ""))}
        payload = bytes(frame.data[:frame.step * frame.height])
        stamp = getattr(header, "stamp", None)
        timestamp = int(getattr(stamp, "sec", 0)) * 1_000_000_000
        timestamp += int(getattr(stamp, "nanosec", 0))
        if self._frame_worker is None:
            # Preserve the direct callback contract used by ROS-free tests and
            # by callers that feed a frame before card start.
            self._publish_frame(payload, metadata, timestamp)
        else:
            self._enqueue_frame(payload, metadata, timestamp)

    def wait_for_jpeg(self, after_sequence=None, timeout_s=5.0):
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._frame_condition:
            baseline = self._frame_sequence if after_sequence is None else after_sequence
            while self._latest_jpeg is None or self._frame_sequence <= baseline:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self._frame_sequence
                self._frame_condition.wait(timeout=remaining)
            return self._latest_jpeg, self._frame_sequence

    def frame_sequence(self):
        with self._frame_condition:
            return self._frame_sequence

    def _state(self):
        result = {
            "state": "running" if self.running else ("error" if self._last_error else "idle"),
            "topic_out": [{"topic": self.topic, "format": "image/jpeg"}],
            "frames_published": self._frames,
            "metadata": dict(self._metadata),
        }
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action, args):
        del args
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._state()
        return None


def _message_text(value):
    size = getattr(value, "size", None)
    value = getattr(value, "data", value)
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (list, tuple, bytes, bytearray, memoryview)):
        raw = bytes(value)
        if isinstance(size, int) and 0 <= size <= len(raw):
            raw = raw[:size]
        return raw.split(b"\0", 1)[0].decode("utf-8", "replace")
    return str(value)


class ExpressionPlugin:
    """Semantic Agent card for vendor-provided face and local motions."""

    PREFIX = "expression"
    EXPRESSIONS = {
        "blink": ("A001", "眨眼"), "raise_eyebrow": ("A002", "挑眉"),
        "gaze": ("A003", "注视"), "close_eyes": ("A004", "闭眼"),
        "frown": ("A005", "皱眉"), "open_mouth": ("A006", "张嘴"),
        "smile": ("A007", "笑"), "pout": ("A008", "嘟嘴"),
        "blow_kiss": ("A009", "飞吻"), "wake_up": ("A017", "苏醒"),
        "shy": ("A018", "害羞"), "affectionate": ("A019", "撒娇"),
        "angry": ("A020", "生气"), "sad": ("A021", "伤心/难过"),
        "surprised": ("A022", "惊讶"), "happy": ("A023", "开心"),
        "distracted": ("A024", "发呆"), "confused": ("A025", "困惑"),
        "anxious": ("A026", "焦虑"), "contempt": ("A027", "轻蔑"),
        "afraid": ("A028", "恐惧"), "thinking": ("A029", "思考"),
        "got_it": ("A030", "想到了"), "sleepy": ("A031", "困"),
        "good_night": ("A032", "睡吧"), "laugh": ("A033", "大笑"),
        "silly_face": ("A034", "鬼脸"),
    }

    def __init__(self, audio: AudioPlugin, motion_catalog: dict[str, dict[str, Any]] | None = None,
                 catalog_available: bool = False):
        self.audio = audio
        self.running = False
        self.EXPRESSIONS = _filter_motion_table(
            type(self).EXPRESSIONS, motion_catalog, catalog_available
        )

    def available_motions(self) -> dict[str, tuple[str, str]]:
        return dict(self.EXPRESSIONS)

    def apply_motion_catalog(self, motion_catalog: dict[str, dict[str, Any]] | None) -> bool:
        filtered = _filter_motion_table(type(self).EXPRESSIONS, motion_catalog, True)
        if not filtered:
            return False
        self.EXPRESSIONS = filtered
        return True

    def play_motion(
        self,
        name: str,
        action_id: str,
        *,
        tool_name: str | None = None,
        follow_up: list[tuple[str, dict]] | None = None,
    ) -> dict:
        if name not in self.EXPRESSIONS:
            raise ValueError("expression.play requires one of the declared expression names")
        legacy_action, _motion_name = self.EXPRESSIONS[name]
        return self.audio.queue_action(
            "play_action",
            {"action": legacy_action},
            action_id,
            tool_name or self.PREFIX,
            follow_up=follow_up,
        )

    def get_tool(self):
        actions = {
            "start": ([], "Prepare the U1 Pro expression action card."),
            "play": (["name"], "Play an expression using its declared readable name."),
            "interrupt": ([], "Interrupt the current expression motion."),
            "stop": ([], "Interrupt the current U1 Pro expression or audio motion."),
            "info": ([], "Read the expression card and active playback state."),
        }
        schema = action_schema(actions, {
            "name": {"type": "string", "enum": sorted(self.EXPRESSIONS), "description": "Declared readable expression name, such as smile or blink."},
            "action_id": {"type": "string", "description": "Optional ACP action correlation ID."},
        })
        schema["x-completion"] = {"actions": ["play"], "timeout": 120}
        schema["x-resource"] = VENDOR_ACTION_RESOURCE
        return tool(self.PREFIX, "actuator", "控制 U1 Pro 预设表情和轻量手势，例如微笑和眨眼；若画布已启用 face_play，优先使用 face_play 即可（无需重复调用本卡）；头部动作由 head 卡片提供。", schema)

    def start(self):
        self.running = True
        return {"state": "ready"}

    def stop(self):
        self.running = False
        stopped = self.audio.stop_owned(self.PREFIX)
        if stopped.get("state") in ("error", "busy"):
            return stopped
        return {**stopped, "state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "play":
            name = str(args.get("name", "")).strip().lower()
            action_id = str(args.get("action_id") or uuid.uuid4())[:128]
            return self.play_motion(name, action_id)
        if action in ("interrupt", "stop"):
            return self.stop()
        if action == "info":
            return {"state": "ready" if self.running else "idle", "active": self.audio.active_snapshot()}
        return None


class FacePlayPlugin:
    """State-linked dialogue choreography card (`face_play`) combining face + head cues.

    Delegates raw facial and head motion catalogs/playback to `ExpressionPlugin`
    and `HeadPlugin` (no duplicated static motion tables), adding:
    - `x-hooks` dialogue-stage choreography (`tilt` → `thinking` → `happy` +
      mid-speech rhythmic keepalive beats → `nod` / `shake`);
    - multi-step face + head mood combos (`welcome`, `agree`, `cheerful`,
      `amazed`, `apologize`, `puzzled`, `inspired`, `farewell`) under one ACP id;
    - Canvas `configSchema` controls with sibling-safe arbitration on `u1_action`.
    """

    PREFIX = "face_play"
    HOOK_TITLES = {
        "on_kws_wakeup": ("唤醒神态", "触发唤醒词时自动播放的表情或头部动作（off 为不触发）"),
        "on_hearing": ("聆听神态", "检测到用户开口说话时自动触发的神态（默认歪头 tilt，思考/说话期间自动抑制）"),
        "on_thinking": ("思考神态", "Agent 开始思考回合时自动触发的神态（默认思考 thinking）"),
        "on_speaking": ("说话神态", "语音播报开始时自动触发的神态（默认微笑 smile，长句自动衔接大笑/微笑）"),
        "on_error": ("异常神态", "Agent 请求异常或报错播报时自动触发的神态（默认摇头 shake）"),
        "on_idle": ("收尾神态", "长句播报或无语音回合结束时自动触发的收尾动作（默认开心 happy）"),
    }

    def __init__(
        self,
        audio: AudioPlugin,
        expression_plugin: ExpressionPlugin,
        head_plugin: HeadPlugin,
        plugin_config: dict[str, Any] | None = None,
        *,
        clock=time.monotonic,
        schedule=None,
        catalog_loader=None,
    ):
        self.audio = audio
        self._expression = expression_plugin
        self._head = head_plugin
        self._raw_plugin_config = dict(plugin_config) if isinstance(plugin_config, dict) else None
        self._catalog_lock = threading.Lock()
        self._catalog_stop = threading.Event()
        self._catalog_thread: threading.Thread | None = None
        self._catalog_loader = catalog_loader
        self._catalog_fail_count = 0
        self._catalog_loaded = bool(self.expressions) or catalog_loader is None
        self._catalog_version = 0
        self._cached_tool: dict | None = None
        self._cached_tool_version: tuple[int, int] | None = None
        self.arbiter = u1_face_play.U1FaceArbiter(
            audio,
            self.expressions,
            plugin_config,
            clock=clock,
            schedule=schedule,
        )
        self.audio.add_completion_listener(self._on_playback_complete)

    @property
    def expressions(self) -> dict[str, tuple[str, str]]:
        """Combined live catalog delegated from `ExpressionPlugin` and `HeadPlugin`."""
        return {
            **self._expression.available_motions(),
            **self._head.available_motions(),
        }

    def _on_playback_complete(self, active: dict, success: bool, _data: dict) -> None:
        if active.get("tool_name") == self.PREFIX:
            self.arbiter.on_playback_finished(
                active.get("vendor_uuid"),
                success,
                action_id=active.get("action_id"),
            )

    def _apply_motion_catalog(self, catalog: dict[str, dict[str, Any]] | None) -> bool:
        if not isinstance(catalog, dict) or not catalog:
            return False
        expr_ok = self._expression.apply_motion_catalog(catalog)
        head_ok = self._head.apply_motion_catalog(catalog)
        if not (expr_ok or head_ok):
            return False
        combined = self.expressions
        self.arbiter.set_available(combined, initial_config=self._raw_plugin_config)
        with self._catalog_lock:
            self._catalog_loaded = True
            self._catalog_version += 1
            self._cached_tool = None
        return True

    def _log_catalog_refresh_failure(self, reason: str) -> None:
        self._catalog_fail_count += 1
        if self._catalog_fail_count == 1 or self._catalog_fail_count % 12 == 0:
            print(
                f"[face_play] motion catalog refresh attempt {self._catalog_fail_count} failed: "
                f"{reason[:160]}",
                flush=True,
            )

    def _ensure_catalog_loaded(self) -> bool:
        if self._catalog_loaded or not callable(self._catalog_loader):
            return self._catalog_loaded
        try:
            catalog = self._catalog_loader()
        except Exception as exc:
            self._log_catalog_refresh_failure(str(exc))
            return False
        if self._apply_motion_catalog(catalog):
            self._catalog_fail_count = 0
            return True
        self._log_catalog_refresh_failure("empty catalog")
        return False

    def _start_catalog_refresh(self) -> None:
        with self._catalog_lock:
            if self._catalog_loaded or not callable(self._catalog_loader):
                return
            if self._catalog_thread is not None and self._catalog_thread.is_alive():
                return
            self._catalog_stop.clear()

            def _loop() -> None:
                while not self._catalog_stop.is_set():
                    if self._ensure_catalog_loaded():
                        return
                    self._catalog_stop.wait(CATALOG_RETRY_SEC)

            thread = threading.Thread(target=_loop, daemon=True, name="u1-face-catalog")
            self._catalog_thread = thread
            thread.start()

    def _config_schema(
        self,
        expressions: dict[str, tuple[str, str]],
        defaults: dict[str, Any],
    ) -> dict:
        choices = [u1_face_play.OFF_CHOICE] + sorted(expressions)
        hook_props = {}
        for hook in u1_face_play.HOOKS:
            title, desc = self.HOOK_TITLES[hook]
            default_val = defaults["effects"].get(hook, u1_face_play.OFF_CHOICE)
            if default_val not in choices:
                default_val = u1_face_play.OFF_CHOICE
            hook_props[hook] = {
                "type": "string",
                "title": title,
                "description": desc,
                "enum": choices,
                "default": default_val,
                "scope": "shared",
            }
        return {
            "type": "object",
            "additionalProperties": False,
            "properties": {
                "auto_enabled": {
                    "type": "boolean",
                    "title": "启用对话状态自动联动",
                    "description": "开启智能控制后，随聆听、思考、说话、收尾与异常状态自动触发面部与头部神态。",
                    "default": defaults["auto_enabled"],
                    "scope": "shared",
                },
                "speaking_keepalive": {
                    "type": "boolean",
                    "title": "长句播报中段自动续播",
                    "description": "语音播报时间较长时，在首段微笑结束后自动衔接一次大笑（laugh）并持续微笑（smile，单轮最多 20 拍），避免后半段僵住。",
                    "default": defaults["speaking_keepalive"],
                    "scope": "shared",
                },
                **hook_props,
                "speaking_beat_pause_sec": {
                    "type": "number",
                    "title": "长句续播停顿间隔（秒）",
                    "description": "长句播报期间相邻两段神态动作之间的自然停顿。",
                    "minimum": 0.3,
                    "maximum": 10.0,
                    "default": defaults["speaking_beat_pause_sec"],
                    "scope": "shared",
                },
                "cooldown_sec": {
                    "type": "number",
                    "title": "同状态冷却时间（秒）",
                    "description": "防止实体面部与头部舵机短时间重复触发。",
                    "minimum": 0.5,
                    "maximum": 30.0,
                    "default": defaults["cooldown_sec"],
                    "scope": "shared",
                },
                "manual_hold_sec": {
                    "type": "number",
                    "title": "手动神态优先保持（秒）",
                    "description": "手动调用神态组合、表情或头部动作后，常规自动状态神态让路的时长（on_error 错误提示在无手动动作执行时仍可优先反馈；原生 TTS 播报期间自动让路，播完即恢复）。",
                    "minimum": 0.0,
                    "maximum": 120.0,
                    "default": defaults["manual_hold_sec"],
                    "scope": "shared",
                },
            },
        }

    def _build_tool(
        self,
        expressions: dict[str, tuple[str, str]],
        defaults: dict[str, Any],
    ) -> dict:
        emotion_guide = u1_face_play.build_emotion_prompt_guide(expressions)
        combos = u1_face_play.available_mood_combos(expressions)
        play_desc = (
            "主动演出「面部表情 + 头部动作」组合神态或单个表情（与感知 tts 的 mouth 通道独立，可在 tts.speak 前或同轮并行调用，实现边说话边做醒目神态）。"
            "每次回复都建议按语境挑一个贴合的组合神态（打招呼用 welcome、解答/讲解用 inspired、赞同用 agree、幽默/夸赞用 cheerful、惊叹用 amazed、抱歉/安慰用 apologize、追问用 puzzled、道别用 farewell）；每轮最多调用一次。"
        )
        if emotion_guide:
            play_desc = f"{play_desc} {emotion_guide}"
        actions = {
            "start": ([], "启用 U1 Pro 对话神态编排与情绪演出卡片（启动本身不触发舵机动作）。"),
            "list": ([], "列出可用的面部+头部组合神态、固件预设表情/头部动作及当前联动配置。"),
            "play": (["name"], play_desc),
            "cancel": ([], "打断本卡片当前正在播放的神态演出（不会干扰其他卡片正在执行的 tts 或 head 动作）。"),
            "interrupt": ([], "立即打断本卡片当前正在播放的神态演出。"),
            "stop": ([], "停止本卡片及对话状态自动神态联动；若本卡片有动作正在播放则一并打断。"),
            "info": ([], "查询卡片启用状态、当前动作队列及神态仲裁统计。"),
        }
        name_prop: dict[str, Any] = {
            "type": "string",
            "description": (
                "神态组合名（优先推荐 welcome/agree/inspired/cheerful/amazed/apologize/puzzled/farewell）"
                "或单个表情/头部动作名（兼容中文如 欢迎/赞同/抱歉/疑惑/开心/大笑/惊讶/点头/歪头）。"
            ),
        }
        combo_keys = list(combos)
        motion_keys = sorted(expressions)
        if combo_keys or motion_keys:
            name_prop["enum"] = combo_keys + motion_keys
            name_prop["oneOf"] = [
                {
                    "const": key,
                    "title": f"{combos[key][1]} ({key}: {'+'.join(combos[key][0])})",
                }
                for key in combo_keys
            ] + [
                {
                    "const": key,
                    "title": (
                        f"{expressions[key][1]} ({key}) — {u1_face_play.EXPRESSION_GUIDES[key]}"
                        if key in u1_face_play.EXPRESSION_GUIDES
                        else f"{expressions[key][1]} ({key})"
                    ),
                }
                for key in motion_keys
            ]
        schema = action_schema(actions, {
            "name": name_prop,
            "action_id": {"type": "string", "description": "可选的 ACP 动作关联 ID；未提供时自动生成 UUID。"},
        })
        schema["x-completion"] = {"actions": ["play"], "timeout": 120}
        schema["x-resource"] = VENDOR_ACTION_RESOURCE
        # `effect` is intentionally omitted from the LLM-visible `action` enum
        # and `x-action-params`, matching AgiBot A3's FacePlayPlugin contract.
        schema["x-hooks"] = {
            hook: {"action": "effect", "params": {"hook_id": hook}}
            for hook in u1_face_play.HOOKS
        }
        tool_desc = (
            "U1 Pro 对话神态编排与情绪演出（面部表情 + 头部动作联动）：x-hooks 在聆听(歪头)/思考/说话(微笑+长句自动续播大笑/微笑)/异常(摇头)/收尾(开心)自动驱动基础神态；"
            "对话回复时建议主动与感知 tts.speak 同轮调用 play 演出更醒目的面部+头部组合神态"
            "（welcome/agree/inspired/cheerful/amazed/apologize/puzzled/farewell）。"
        )
        definition = tool(
            self.PREFIX,
            "actuator",
            tool_desc,
            schema,
        )
        definition["configSchema"] = self._config_schema(expressions, defaults)
        return definition

    def get_tool(self) -> dict:
        # `DriverBundle.dispatch()` calls `get_tool()` on every MCP call; cache
        # by `(catalog_version, config_version)` so schema lookup is side-effect-free
        # and never acquires `AudioPlugin._lock` or mutates arbiter state.
        version = (self._catalog_version, self.arbiter.config_version)
        cached = self._cached_tool
        if cached is not None and self._cached_tool_version == version:
            return cached
        with self._catalog_lock:
            version = (self._catalog_version, self.arbiter.config_version)
            if self._cached_tool is not None and self._cached_tool_version == version:
                return self._cached_tool
            definition = self._build_tool(self.expressions, self.arbiter.config_snapshot())
            self._cached_tool = definition
            self._cached_tool_version = version
            return definition

    def start(self):
        # `DriverBundle.start_all()` runs at container boot; keep `canvas_active`
        # false until Agent Core explicitly dispatches `start` for a Canvas card.
        # If the firmware catalog was empty at boot, retry in the background so
        # `face_play` recovers without a container restart (AgiBot A3 pattern).
        if not self._catalog_loaded and callable(self._catalog_loader):
            self._start_catalog_refresh()
        return {"state": "ready"}

    def stop(self):
        self._catalog_stop.set()
        self.arbiter.set_canvas_active(False)
        self.arbiter.note_cancelled()
        return self.audio.stop_owned(self.PREFIX)

    def _list_expressions(self) -> list[dict[str, str]]:
        expressions = self.expressions
        return [
            {
                "name": key,
                "motion_id": expressions[key][0],
                "label": expressions[key][1],
                "recommended_for": u1_face_play.EXPRESSION_GUIDES.get(key, ""),
            }
            for key in sorted(expressions)
        ]

    def _list_combos(self) -> list[dict[str, Any]]:
        combos = u1_face_play.available_mood_combos(self.expressions)
        return [
            {
                "name": key,
                "steps": list(steps),
                "description": desc,
            }
            for key, (steps, desc) in combos.items()
        ]

    def _delegate_play_step(
        self,
        motion_key: str,
        action_id: str,
        follow_up: list[tuple[str, dict]] | None = None,
    ) -> dict:
        if motion_key in self._expression.available_motions():
            return self._expression.play_motion(
                motion_key, action_id, tool_name=self.PREFIX, follow_up=follow_up
            )
        if motion_key in self._head.available_motions():
            return self._head.play_motion(
                motion_key, action_id, tool_name=self.PREFIX, follow_up=follow_up
            )
        raise ValueError("face_play.play requires one of the declared expression or mood names")

    def dispatch(self, action, args):
        if action == "start":
            self.arbiter.set_canvas_active(True, args.get("instance_id"))
            return {"state": "ready", **self.arbiter.info()}
        if action == "stop":
            still_active = self.arbiter.set_canvas_active(False, args.get("instance_id"))
            stopped = {"state": "idle", "interrupted": False}
            if not still_active:
                stopped = self.audio.stop_owned(self.PREFIX)
                if stopped.get("state") in ("error", "busy"):
                    return stopped
                self.arbiter.note_cancelled()
            return {
                "state": "ready" if still_active else "idle",
                "interrupted": bool(stopped.get("interrupted")),
            }
        if action in ("cancel", "interrupt"):
            stopped = self.audio.stop_owned(self.PREFIX)
            if stopped.get("state") in ("error", "busy"):
                return stopped
            self.arbiter.note_cancelled()
            info = self.arbiter.info()
            return {
                "state": "ready" if info["canvas_active"] else "idle",
                "interrupted": bool(stopped.get("interrupted")),
            }
        if action == "config":
            clean = {
                k: v for k, v in args.items()
                if not str(k).startswith("_") and k != "instance_id"
            }
            applied = self.arbiter.configure(clean)
            cancel_deferred: str | None = None
            if not applied["auto_enabled"]:
                stopped = self.audio.cancel_auto()
                if stopped.get("state") in ("error", "busy"):
                    cancel_deferred = str(
                        stopped.get("reason")
                        or stopped.get("interrupt_error")
                        or stopped.get("state")
                    )
                else:
                    self.arbiter.note_auto_cancelled()
            info = self.arbiter.info()
            result: dict[str, Any] = {
                "state": "ready" if info["canvas_active"] else "idle",
                "config": applied,
            }
            if cancel_deferred is not None:
                result["cancel_deferred"] = cancel_deferred
            return result
        if action == "list":
            info = self.arbiter.info()
            expressions = self.expressions
            return {
                "state": "ready" if info["canvas_active"] else "idle",
                "combos": self._list_combos(),
                "expressions": self._list_expressions(),
                "prompt_guide": u1_face_play.build_emotion_prompt_guide(expressions),
                "config": info["config"],
            }
        if action == "play":
            expressions = self.expressions
            raw_name = args.get("name") or args.get("expression") or args.get("emotion") or ""
            resolved = u1_face_play.resolve_play_steps(raw_name, expressions)
            if resolved is None:
                raise ValueError("face_play.play requires one of the declared expression or mood names")
            resolved_name, steps, desc = resolved
            first_key, first_id, first_label = steps[0]
            follow_up = [("play_action", {"action": motion_id}) for _k, motion_id, _lbl in steps[1:]]
            action_id = str(args.get("action_id") or uuid.uuid4())[:128]
            self.arbiter.prepare_manual_play()
            queued = self._delegate_play_step(first_key, action_id, follow_up=follow_up or None)
            if queued.get("state") == "queued":
                returned_uuid = _vendor_action_uuid(queued.get("request") or {})
                active = self.audio.active_snapshot()
                vendor_uuid = (
                    active.get("vendor_uuid")
                    if active and active.get("action_id") == action_id
                    else returned_uuid
                )
                self.arbiter.note_manual_play(resolved_name, vendor_uuid, action_id=action_id)
                step_names = [step_key for step_key, _mid, _lbl in steps]
                print(
                    f"[face_play] manual play={resolved_name} steps={step_names} motion={first_id}",
                    flush=True,
                )
                return {
                    **queued,
                    "expression": resolved_name,
                    "motion_id": first_id,
                    "label": desc if len(steps) > 1 else first_label,
                    "steps": step_names,
                }
            return queued
        if action == "effect":
            hook = str(args.get("hook_id") or "").strip()
            return self.arbiter.on_hook(hook)
        if action == "info":
            active = self.audio.active_snapshot()
            info = self.arbiter.info()
            return {
                "state": "ready" if info["canvas_active"] else "idle",
                "active": active,
                **info,
            }
        return None

class _SystemSwitchPlugin:
    """Expose one documented vendor system switch as a small Agent card."""

    def __init__(self, nodes: U1Nodes, prefix: str, set_name: str, get_name: str,
                 description: str):
        self.nodes = nodes
        self.PREFIX = prefix
        self.set_name = set_name
        self.get_name = get_name
        self.description = description

    def get_tool(self):
        actions = {
            "start": ([], "Prepare this U1 Pro system switch card."),
            "stop": ([], "Stop this U1 Pro system switch card without changing the robot capability setting."),
            "enable": ([], "Enable this U1 Pro system capability."),
            "disable": ([], "Disable this U1 Pro system capability."),
            "status": ([], "Read the current U1 Pro system capability state."),
        }
        return tool(self.PREFIX, "actuator", self.description,
                    action_schema(actions, {}))

    def start(self):
        return {"state": "ready"}

    def stop(self):
        return {"state": "idle"}

    def dispatch(self, action, args):
        del args
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "enable":
            return self.nodes.set_system_enabled(self.set_name, True)
        if action == "disable":
            return self.nodes.set_system_enabled(self.set_name, False)
        if action == "status":
            return self.nodes.get_system_enabled(self.get_name)
        return None


class SystemControlsPlugin:
    """Control the three independent vendor switches from one Agent card."""

    PREFIX = "system_controls"
    SWITCHES = {
        "wakeup": ("wakeup_enabled", "wakeup_enabled_state"),
        "wakeup_followup": ("wakeup_followup", "wakeup_followup_state"),
        "visual_behavior": ("vision_enabled", "vision_enabled_state"),
    }

    def __init__(self, nodes: U1Nodes):
        self.nodes = nodes

    def get_tool(self):
        actions = {
            "start": ([], "Prepare the system controls card."),
            "stop": ([], "Stop the card without changing robot settings."),
            "status": (["control"], "Read one or all current U1 Pro system control states."),
            "enable": (["control"], "Enable one U1 Pro system behavior."),
            "disable": (["control"], "Disable one U1 Pro system behavior."),
        }
        return tool(self.PREFIX, "actuator",
                    "Control built-in wakeup, post-wakeup dialog, and autonomous visual behavior. "
                    "Disabling visual behavior stops vendor visual following/idle behavior, but "
                    "does not prevent head motions explicitly requested through expression/head cards.",
                    action_schema(actions, {"control": {
                        "type": "string", "enum": ["wakeup", "wakeup_followup", "visual_behavior", "all"],
                        "description": "Which independent system behavior to control.",
                    }}))

    def start(self):
        return {"state": "ready"}

    def stop(self):
        return {"state": "idle"}

    def _read(self, control):
        set_name, get_name = self.SWITCHES[control]
        return self.nodes.get_system_enabled(get_name)

    def dispatch(self, action, args):
        if action not in {"start", "stop", "status", "enable", "disable"}:
            return None
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        control = args.get("control")
        targets = list(self.SWITCHES) if control == "all" else [control]
        if any(item not in self.SWITCHES for item in targets):
            raise ValueError("control must be wakeup, wakeup_followup, visual_behavior, or all")
        if action == "status":
            states = {item: self._read(item) for item in targets}
            return states if control == "all" else states[control]
        if action in {"enable", "disable"}:
            enabled = action == "enable"
            results = {item: self.nodes.set_system_enabled(self.SWITCHES[item][0], enabled)
                       for item in targets}
            return results if control == "all" else results[control]
        return None


class HeadPlugin:
    """Play documented, safe preset head motions; raw joint control is unsupported."""

    PREFIX = "head"
    HEAD_ACTIONS = {
        "look_down": ("A012", "低头"),
        "look_up": ("A013", "抬头"),
        "nod": ("A014", "点头"),
        "shake": ("A011", "摇头"),
        "tilt": ("A010", "歪头"),
    }

    def __init__(self, audio: AudioPlugin, motion_catalog: dict[str, dict[str, Any]] | None = None,
                 catalog_available: bool = False):
        self.audio = audio
        self.running = False
        self.HEAD_ACTIONS = _filter_motion_table(
            type(self).HEAD_ACTIONS, motion_catalog, catalog_available
        )

    def available_motions(self) -> dict[str, tuple[str, str]]:
        return dict(self.HEAD_ACTIONS)

    def apply_motion_catalog(self, motion_catalog: dict[str, dict[str, Any]] | None) -> bool:
        filtered = _filter_motion_table(type(self).HEAD_ACTIONS, motion_catalog, True)
        if not filtered:
            return False
        self.HEAD_ACTIONS = filtered
        return True

    def play_motion(
        self,
        name: str,
        action_id: str,
        *,
        tool_name: str | None = None,
        follow_up: list[tuple[str, dict]] | None = None,
    ) -> dict:
        if name not in self.HEAD_ACTIONS:
            raise ValueError("head.play requires one of the declared head motion names")
        legacy_action, _motion_name = self.HEAD_ACTIONS[name]
        return self.audio.queue_action(
            "play_action",
            {"action": legacy_action},
            action_id,
            tool_name or self.PREFIX,
            follow_up=follow_up,
        )

    def get_tool(self):
        actions = {
            "start": ([], "Prepare the U1 Pro head action card."),
            "play": (["name"], "Play a documented preset head motion by readable name."),
            "interrupt": ([], "Interrupt the current head motion."),
            "stop": ([], "Interrupt the current head motion."),
            "info": ([], "Read head action card state."),
        }
        schema = action_schema(actions, {
            "name": {"type": "string", "enum": sorted(self.HEAD_ACTIONS),
                     "description": "Readable head motion name."},
            "action_id": {"type": "string", "description": "Optional ACP action correlation ID."},
        })
        schema["x-completion"] = {"actions": ["play"], "timeout": 120}
        schema["x-resource"] = VENDOR_ACTION_RESOURCE
        return tool(self.PREFIX, "actuator",
                    "控制 U1 Pro 预设头部动作，不提供原始关节角度控制。",
                    schema)

    def start(self):
        self.running = True
        return {"state": "ready"}

    def stop(self):
        self.running = False
        stopped = self.audio.stop_owned(self.PREFIX)
        if stopped.get("state") in ("error", "busy"):
            return stopped
        return {**stopped, "state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "play":
            name = str(args.get("name", "")).strip().lower()
            action_id = str(args.get("action_id") or uuid.uuid4())[:128]
            return self.play_motion(name, action_id)
        if action in ("interrupt", "stop"):
            return self.stop()
        if action == "info":
            return {"state": "ready" if self.running else "idle"}
        return None


class _LifecyclePlugin:
    """Close the shared ROS nodes after all functional cards have stopped."""

    PREFIX = "lifecycle"

    def __init__(self, nodes: U1Nodes):
        self.nodes = nodes
        self.closed = False

    def get_tools(self):
        return []

    def start(self):
        if self.closed:
            raise RuntimeError("U1 Pro lifecycle is already closed")

    def stop(self):
        if self.closed:
            return
        self.closed = True
        self.nodes.close()

    def dispatch(self, action, args):
        del action, args
        return None


def build_plugins(config: dict, namespace: str, ros) -> list:
    nodes = U1Nodes(config, namespace, ros)
    # Authenticate before DriverBundle is created or the MCP endpoint is registered.
    try:
        nodes.initialize_robot()
    except Exception:
        try:
            nodes.close()
        except Exception:
            pass
        try:
            ros.shutdown()
        except Exception:
            pass
        raise
    # Keep cleanup first so DriverBundle.stop_all() runs it last, after every
    # card has disabled its vendor resources and stopped publishing.
    audio = AudioPlugin(nodes)
    # The firmware catalog is authoritative.  If it is unavailable, the
    # motion cards remain present but expose no actions instead of advertising
    # firmware-dependent static aliases. Song motions (A1xx) are intentionally
    # not mapped into either semantic card.
    motion_catalog = nodes.motion_catalog() if hasattr(nodes, "motion_catalog") else {}
    catalog_available = hasattr(nodes, "motion_catalog")
    camera_left = EyeCameraPlugin(nodes, "left")
    camera_right = EyeCameraPlugin(nodes, "right")
    expression_plugin = ExpressionPlugin(audio, motion_catalog, catalog_available)
    head_plugin = HeadPlugin(audio, motion_catalog, catalog_available)
    face_play_cfg = (config.get("plugins") or {}).get("face_play") if isinstance(config, dict) else None
    plugins = [_LifecyclePlugin(nodes), MicPlugin(nodes), SpeakerPlugin(nodes), audio,
               expression_plugin,
               FacePlayPlugin(
                   audio,
                   expression_plugin,
                   head_plugin,
                   face_play_cfg,
                   catalog_loader=(
                       (lambda: nodes.motion_catalog(quiet=True))
                       if catalog_available
                       else None
                   ),
               ),
               head_plugin,
               SystemControlsPlugin(nodes),
               camera_left, camera_right]
    return plugins
