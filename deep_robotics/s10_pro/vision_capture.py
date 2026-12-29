"""S10 Pro vision_capture: archive the front camera as photos and 10 s videos.

The S10 has no camera topic in the robot domain: ``S10Nodes`` pulls the AOS
RTSP streams with ffmpeg on demand, rectifies them and publishes 640x360 JPEGs
into Agent Core's domain through ``CoreBridge``. This card reuses that stream
instead of opening a second RTSP connection:

* photos read ``S10Nodes.front_camera_frame()`` — the newest published front
  frame, stamped with ``time.monotonic()`` and the undistortion generation;
* videos tap the bridge lanes ``camera_front`` and ``mic_audio`` in-process
  (``av_recording.py``), keeping the publisher's header stamps.

Both hold the front lane through ``acquire_camera`` while they run, so a
capture works with no canvas preview open and never stops one that is. Each
acquisition uses its own owner token (``vision_capture:<id>``): ``S10Nodes``
keeps owners in a set, so a shared name would let a photo taken during a
recording release the recording's hold and stop the RTSP pull.

The microphone card owns ``arecord``; this card never starts it. With
``include_audio`` (the default) a take carries an audio track only when the mic
card is already capturing, otherwise it records silent video and says so.

Archive rules (names, atomic writes, list/delete, result envelope) and the
recording lifecycle (one take at a time, cancel wins, exactly one ACP terminal
event) come from ``common/snapshot_archive.py``; the action contract matches the
A3 card so a skill can call either robot the same way.
"""

from __future__ import annotations

import importlib
import math
import sys
import threading
import time
from array import array
from pathlib import Path
from uuid import uuid4

from common import snapshot_archive as sa
from deep_robotics.s10_pro.media_collect import jpeg_dimensions

NAME = "vision_capture"
LANE = "camera_front"
AUDIO_LANE = "mic_audio"
AUTO_PREFIX = "front"
OWNER = NAME
# The front lane republishes at up to 15 fps; a frame older than this means the
# pull stalled, and an archive must not pass an old picture off as "now".
DEFAULT_MAX_FRAME_AGE_S = 2.0
# Cold start: RTSP connect + first decoded keyframe. An estimate, not yet
# measured on the robot; the same 5 s budget as the recorder's start timeout.
DEFAULT_FRAME_WAIT_S = 5.0
DEFAULT_RECORD_DURATION_S = 10
DEFAULT_INCLUDE_AUDIO = True
DEFAULT_MIC_WINDOW_S = 0.4
DEFAULT_OUTPUT_DIR = "/opt/phanthy-motus/data/vision_capture"

# The actuator contract in one place: get_tool() and dispatch() both read it.
ACTIONS = {
    "capture_photo": {"params": ("image_name", "photo_name"),
                      "description": "保存前置相机当前画面为 JPEG（640x360，已去畸变）。",
                      "handler": "_capture_photo"},
    "list": {"params": (), "description": "列出已保存的照片和录像。", "handler": "_list"},
    "delete": {"params": ("name",), "description": "按完整文件名删除照片或录像。",
               "handler": "_delete"},
    "info": {"params": (), "description": "查看存档目录、前置相机状态、最近一次拍照与录像结果。",
             "handler": "_info"},
    "record_video": {"params": ("include_audio",),
                     "description": "用前置相机录 10 秒视频（固定时长）；麦克风卡在采集时带音轨，否则录无声视频并说明。",
                     "handler": "_start_video_recording"},
}

PROPERTIES = {
    "action": {"type": "string", "enum": list(ACTIONS)},
    "image_name": {"type": "string", "description": "照片文件名，不含 .jpg；留空则自动命名。"},
    "photo_name": {"type": "string", "deprecated": True,
                   "description": "image_name 的过渡别名；新调用请用 image_name。"},
    "name": {"type": "string", "description": "删除时填写完整文件名（.jpg 或 .mp4）。"},
    "include_audio": {"type": "boolean", "default": True,
                      "description": "true 时若麦克风卡正在采集则带音轨，否则录无声视频并在回执说明；false 只录视频。"},
}


def unconfigured_lane_message(what):
    """Why acquire_camera returned False, for the photo and the recording path."""
    return f"前置相机 {LANE} 未配置 RTSP 流或媒体拉流未开启，无法{what}"


def _owner_token():
    """A camera owner name unique to one photo or one recording."""
    return f"{OWNER}:{uuid4().hex[:12]}"


class _FrontFrames:
    """FrameSource over ``S10Nodes.front_camera_frame()``.

    ``take_frame`` holds the front lane while it waits, so a photo works with
    no canvas preview open. A frame is accepted when it is at most
    ``max_age_s`` old and was made under the current undistortion generation.
    """

    def __init__(self, nodes, max_age_s, wait_s, clock=time.monotonic, sleep=time.sleep):
        self._nodes = nodes
        self._max_age_s = float(max_age_s)
        self._wait_s = float(wait_s)
        self._clock = clock
        self._sleep = sleep

    def _generation(self):
        controller = getattr(self._nodes, "camera_undistortion", None)
        return controller.generation(LANE) if controller is not None else None

    def _current(self):
        """``(data, age_s)`` of a usable frame, or None."""
        getter = getattr(self._nodes, "front_camera_frame", None)
        frame = getter() if getter is not None else None
        if not frame:
            return None
        generation, stamped, data = frame
        if generation != self._generation():
            return None  # rectification switched since this frame was made
        age = self._clock() - stamped
        if age < 0 or age > self._max_age_s:
            return None
        return bytes(data), age

    def take_frame(self):
        if self._nodes is None or not hasattr(self._nodes, "front_camera_frame"):
            raise sa.FrameUnavailable("前置相机链路不可用（驱动未接入 ROS 运行时）")
        acquire = getattr(self._nodes, "acquire_camera", None)
        release = getattr(self._nodes, "release_camera", None)
        held = False
        owner = _owner_token()
        try:
            if acquire is not None:
                # S10Nodes.acquire_camera returns False for a lane with no
                # RTSP URL or with media_workers off; waiting frame_wait_s for
                # a frame that can never come would misreport a config error
                # as a slow stream.
                if acquire(LANE, owner) is False:
                    raise sa.FrameUnavailable(unconfigured_lane_message("获取画面"))
                held = True
            deadline = self._clock() + self._wait_s
            while True:
                current = self._current()
                if current is not None:
                    data, age = current
                    return sa.Frame(data, age)
                if self._clock() >= deadline:
                    raise sa.FrameUnavailable(
                        f"前置相机 {self._wait_s:g} s 内没有新画面；确认 RTSP 流正常后重试")
                self._sleep(0.05)
        finally:
            if held and release is not None:
                release(LANE, owner)

    def frame_info(self):
        active = getattr(self._nodes, "camera_active", None)
        current = self._current() if self._nodes is not None else None
        info = {"camera_active": bool(active(LANE)) if active is not None else False,
                "frame_fresh": current is not None}
        if current is not None:
            info["frame_age_s"] = round(current[1], 2)
        return info


class _OneShotFrames:
    """FrameSource for one photo: wraps one take from the real source and
    keeps the frame handed out on this per-call object.

    ``save_photo`` calls ``take_frame`` only after its name checks pass, so a
    rejected name still never touches the camera; holding the frame per call
    (not on the shared ``_FrontFrames``) keeps a concurrent photo from
    changing the dimensions reported for this file.
    """

    def __init__(self, source):
        self._source = source
        self.frame = None

    def take_frame(self):
        self.frame = self._source.take_frame()
        return self.frame

    def frame_info(self):
        # Required by sa.FrameSource; save_photo itself only calls take_frame.
        return self._source.frame_info()


class S10VisionCapturePlugin:
    PREFIX = NAME

    def __init__(self, config, nodes, *, recorder=None, clock=time.monotonic, sleep=time.sleep):
        settings = dict((config or {}).get(NAME) or {})
        self._nodes = nodes
        self._clock = clock
        self._sleep = sleep
        self._output_dir = Path(settings.get("output_dir", DEFAULT_OUTPUT_DIR))
        self._max_frame_age_s = float(settings.get("max_frame_age_s", DEFAULT_MAX_FRAME_AGE_S))
        self._frame_wait_s = float(settings.get("frame_wait_s", DEFAULT_FRAME_WAIT_S))
        self._mic_window_s = float(settings.get("mic_window_s", DEFAULT_MIC_WINDOW_S))
        self._source = _FrontFrames(nodes, self._max_frame_age_s, self._frame_wait_s,
                                    clock=clock, sleep=sleep)
        self._last_capture = None
        self._last_mic_probe = None
        self._recorder = recorder or sa.RecordingSlot(self.PREFIX, failure_code="AV_RECORD_FAILED")

    # -- tool card --

    def get_tool(self):
        return {
            "name": NAME, "type": "actuator", "multiInstance": False,
            "description": "把山猫 S10 Pro 前置相机当前画面拍成照片，或录 10 秒视频，保存到机器人上；可列出、删除存档。",
            "inputSchema": {
                "type": "object",
                "properties": dict(PROPERTIES),
                "required": ["action"], "additionalProperties": False,
                # capture_photo returns the file synchronously; record_video
                # finishes through an ACP completion event.
                "x-completion": {"actions": ["record_video"],
                                 "timeout": DEFAULT_RECORD_DURATION_S + 45},
                "x-action-params": {
                    name: {"params": list(spec["params"]), "description": spec["description"]}
                    for name, spec in ACTIONS.items()
                },
            },
        }

    def start(self):
        return sa.ok("ready")

    def stop(self):
        return self._recorder.stop()

    def response_sent(self, action_id):
        """MCP wrote the reply carrying *action_id*; RecordingSlot decides."""
        self._recorder.response_sent(action_id)

    def dispatch(self, action, args):
        args = dict(args or {})
        args.pop("_tool_name", None)
        args.pop("instance_id", None)
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        spec = ACTIONS.get(action)
        if spec is None:
            return sa.error("UNKNOWN_ACTION", f"unsupported action: {action}")
        unexpected = sorted(set(args) - set(spec["params"]))
        if unexpected:
            return sa.error("INVALID_ARGUMENT", f"{action} does not take {', '.join(unexpected)}")
        for key in ("image_name", "photo_name", "name"):
            if key in args and args[key] is not None and not isinstance(args[key], str):
                return sa.error("INVALID_ARGUMENT", f"{key} must be a string")
        return getattr(self, spec["handler"])(args)

    # -- photos --

    def _capture_photo(self, args):
        source = _OneShotFrames(self._source)
        result = sa.save_photo(source, self._output_dir, args.get("image_name"),
                               photo_name=args.get("photo_name"), auto_prefix=AUTO_PREFIX)
        if result.get("ok"):
            dims = jpeg_dimensions(source.frame.data)
            if dims:
                result["image_width"], result["image_height"] = dims
            result["camera"] = LANE
        self._last_capture = {"status": result["state"], "result": result}
        return result

    def _list(self, _args):
        return sa.list_all(self._output_dir)

    def _delete(self, args):
        return sa.delete_by_ext(self._output_dir, args.get("name"))

    def _info(self, _args=None):
        frame = self._source.frame_info()
        return sa.ok(
            "ready", output_dir=str(self._output_dir),
            photos_dir=str(self._output_dir / "photos"),
            videos_dir=str(self._output_dir / "videos"),
            camera=LANE, max_frame_age_s=self._max_frame_age_s,
            frame_wait_s=self._frame_wait_s, **frame,
            last_capture=self._last_capture,
            last_recording=self._recorder.last,
            last_mic_probe=self._last_mic_probe)

    # -- recording --

    def _start_video_recording(self, args):
        include_audio = args.get("include_audio", DEFAULT_INCLUDE_AUDIO)
        if type(include_audio) is not bool:
            return sa.error("INVALID_AUDIO_OPTION", "include_audio must be a boolean")
        if self._bridge() is None:
            return sa.error("CAMERA_UNAVAILABLE", "前置相机链路不可用（驱动未接入 ROS 运行时）")
        admitted = self._recorder.start(
            self._record_av, duration_s=DEFAULT_RECORD_DURATION_S, include_audio=include_audio)
        if not admitted["ok"]:
            return admitted
        return {**admitted, "media_type": "video",
                "requested_duration_s": DEFAULT_RECORD_DURATION_S,
                "include_audio": include_audio,
                "message": "Video recording started; completion will be reported asynchronously."}

    def _bridge(self):
        bridge = getattr(self._nodes, "bridge", None)
        if bridge is None or not hasattr(bridge, "add_tap"):
            return None
        return bridge

    def _record_av(self, session):
        module = import_av_recording()
        bridge = self._bridge()
        collect_audio = False
        if session.include_audio:
            probe = self._probe_mic(bridge, session.cancel_event)
            if probe is None:
                return sa.error("RECORD_CANCELLED", "Video recording was cancelled")
            self._last_mic_probe = probe
            collect_audio = probe["audio_state"] == "ok"
            # Level readings travel with the result: on the robot they tell a
            # silent microphone from a quiet one when a take comes out no_signal.
            # include_audio says whether the file has an audio track (as on
            # A3); audio_requested keeps what the caller asked for, so a skill
            # can tell "audio off" from "audio asked for, mic not capturing".
            audio_meta = {"audio_requested": True,
                          "audio_source": "mic" if collect_audio else "none",
                          "audio_rms_db": probe["audio_rms_db"],
                          "audio_peak_db": probe["audio_peak_db"]}
            if not collect_audio:
                audio_meta["audio_state"] = probe["audio_state"]
        else:
            audio_meta = {"audio_requested": False, "audio_source": "none",
                          "audio_state": "disabled"}
        nodes = self._nodes
        owner = _owner_token()
        source = module.BridgeInput(
            bridge, LANE, AUDIO_LANE, collect_audio=collect_audio,
            acquire_camera=(lambda: nodes.acquire_camera(LANE, owner))
            if hasattr(nodes, "acquire_camera") else None,
            release_camera=(lambda: nodes.release_camera(LANE, owner))
            if hasattr(nodes, "release_camera") else None,
            unconfigured_message=unconfigured_lane_message("录像"))
        host = module.RecordingHost(
            output_dir=self._output_dir, source=source,
            timestamp_source="bridge_publish_header", camera=LANE,
            start_timeout_s=self._frame_wait_s)
        result = module.record_av(host, session, collect_audio=collect_audio, audio_meta=audio_meta)
        if result.get("ok") and result.get("file_path"):
            path = Path(result["file_path"])
            result["filename"] = path.name
            result["channel_reply_path"] = sa.build_channel_path(path, self._output_dir)
        return result

    # -- microphone --

    def _probe_mic(self, bridge, cancel=None):
        """Listen on the mic lane briefly; the mic card must already be capturing.

        Returns None when *cancel* is set during the window, so a ``stop`` issued
        right after admission is not delayed by the probe.
        """
        chunks = []
        chunks_lock = threading.Lock()

        def listen(message):
            # Same filter the recorder applies at its input: a second
            # publisher's non-PCM payload must not be read as s16le here, or
            # the probe reports ok for bytes the take will discard.
            if getattr(message, "format", None) != "audio/pcm-16k":
                return
            data = bytes(getattr(message, "data", b"") or b"")
            # listen() runs on the mic publisher's thread. It can still be
            # mid-call just after remove_tap returns, so the list is only
            # touched under the lock, on both sides.
            with chunks_lock:
                chunks.append(data)

        bridge.add_tap(AUDIO_LANE, listen)
        try:
            deadline = self._clock() + self._mic_window_s
            while self._clock() < deadline:
                if cancel is not None and cancel.is_set():
                    return None
                self._sleep(0.02)
        finally:
            bridge.remove_tap(AUDIO_LANE, listen)
        with chunks_lock:
            received = b"".join(chunks)
        stats = _analyze_pcm(received)
        if stats["received"] == 0:
            state = "mic_not_capturing"
        elif not stats["has_signal"]:
            state = "no_signal"
        else:
            state = "ok"
        return {"audio_state": state, "audio_rms_db": stats["rms_db"],
                "audio_peak_db": stats["peak_db"], "window_s": self._mic_window_s}


def _analyze_pcm(pcm):
    usable = len(pcm) - (len(pcm) % 2)
    if usable <= 0:
        return {"received": 0, "has_signal": False, "rms_db": None, "peak_db": None}
    values = array("h", pcm[:usable])
    if sys.byteorder != "little":
        values.byteswap()
    peak = max(max(values), -min(values))
    rms = math.sqrt(sum(value * value for value in values) / len(values))

    def db(level):
        return round(20 * math.log10(level / 32768.0), 1) if level > 0 else None

    return {"received": len(values), "has_signal": any(values),
            "rms_db": db(rms), "peak_db": db(peak)}


def import_av_recording():
    """Lazy import keeps the card importable without ffmpeg installed.

    One import path only: ``av_recording`` itself imports
    ``media_collect`` through the package, so when the package path is
    broken the module raises ``ImportError`` regardless of the name used
    to reach it. The reason is kept in the raised error, so a broken
    install does not surface as a bare "module unavailable".
    """
    try:
        return importlib.import_module("deep_robotics.s10_pro.av_recording")
    except ImportError as exc:
        raise RuntimeError(f"av_recording import failed: {exc}") from exc
