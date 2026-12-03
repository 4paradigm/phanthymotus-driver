"""Persistent A3 photos and videos from the camera streams the relay decoded.

The deployed A3 does not encode images in this container: the host Jazzy relay
publishes ``CompressedImage`` JPEG into the core domain, and ``A3Nodes`` keeps the
newest frame per camera for the canvas.  This card copies that frame to disk and,
for video, pipes successive frames into ffmpeg.

The action set, parameter names, return shape and ACP completion follow the
``vision_capture`` contract Q5 defined (``robotera/q5_bundle/vision_capture.py``;
unitree/go2 spells out that it "keeps the Q5 vision_capture action/ACP contract").
Two additions are A3-only and additive, so a caller written against the Q5 card
still works: ``camera`` selects among A3's eight streams, and ``list_cameras``
reports which of them are live.

Three deliberate limits:

* **No second subscription.**  Reusing the relayed frame means a capture cannot
  disagree with what the operator was looking at, and it adds no DDS load.
* **No image codec dependency.**  The bytes are already JPEG.  Video shells out
  to ffmpeg exactly as Q5 does; nothing here needs OpenCV or numpy.
* **A stale frame is reported, not written.**  The canvas can freeze on a camera
  that stopped publishing, so the newest frame may be minutes old.  Handing that
  back as a fresh photo, or encoding it as if the robot were looking at
  something, is the quiet kind of lie this repo rejects.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

CARD = "vision_capture"
DEFAULT_OUTPUT_DIR = "/opt/phanthy-motus/data/vision_capture"
DEFAULT_FPS = 15
DEFAULT_MAX_DURATION_S = 30
DEFAULT_MAX_FRAME_AGE_S = 3.0
_MAX_FPS = 15
_MAX_DURATION_S = 30

DESCRIPTION = (
    "拍摄并保存 A3 相机照片（JPEG），或录制一段 MP4 视频。"
    "复用画布上已经在转发的同一帧，不额外订阅；帧过期会拒绝，不把旧画面当新照片。"
)

ACTIONS = {
    "start": ([], "检查相机流是否就绪"),
    "capture_photo": (["camera"], "拍摄并保存一张当前相机照片"),
    "record_video": (["camera", "duration_s"], "录制并保存 1–30 秒视频，默认 5 秒"),
    "list_cameras": ([], "列出可用相机、是否已收到帧、当前帧龄"),
    "info": ([], "查看保存目录、帧率、时长上限与录制状态"),
    "stop": ([], "停止卡片；进行中的录制会结束并回报"),
}


def _positive_float(raw, default):
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(value) or value <= 0.0:
        return default
    return value


def _clamp_int(raw, low, high, default):
    # bool is an int subclass; `True` here would silently mean one second.
    if isinstance(raw, bool):
        return default
    try:
        value = int(raw)
    except (TypeError, ValueError):
        return default
    return max(low, min(high, value))


class VisionCapturePlugin:
    def __init__(self, nodes, plugin_config=None, acp_notify=None):
        self.nodes = nodes
        self._acp_notify = acp_notify
        cfg = plugin_config or {}
        self._output_dir = Path(str(cfg.get("output_dir") or DEFAULT_OUTPUT_DIR)).expanduser()
        self._photos_dir = self._output_dir / "photos"
        self._videos_dir = self._output_dir / "videos"
        self._fps = _clamp_int(cfg.get("fps"), 1, _MAX_FPS, DEFAULT_FPS)
        self._max_duration_s = _clamp_int(cfg.get("max_duration_s"), 1, _MAX_DURATION_S,
                                          DEFAULT_MAX_DURATION_S)
        self._max_age = _positive_float(cfg.get("max_frame_age_s"), DEFAULT_MAX_FRAME_AGE_S)
        self._recording_lock = threading.Lock()
        self._active = None

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        return {"state": "ready" if self._cameras() else "error",
                "cameras": self._cameras()}

    def stop(self):
        # Q5 does the same: a redeploy must not leave Agent Core holding a
        # pending action whose encoder thread just died with the process.
        return self._stop_recording()

    # -- helpers -----------------------------------------------------------

    def _cameras(self):
        """Camera names as the canvas knows them (no internal ``camera_`` prefix)."""
        prefix = "camera_"
        return [k[len(prefix):] for k in self.nodes.camera_stream_keys()]

    def _resolve_camera(self, args):
        cameras = self._cameras()
        if not cameras:
            raise ValueError("没有已配置的相机流；先在 config.yaml 的 plugins.camera.streams 里选")
        name = str(args.get("camera") or "").strip()
        if not name:
            if len(cameras) == 1:
                return cameras[0]
            raise ValueError(f"camera 必填；可用：{cameras}")
        if name.startswith("camera_"):
            name = name[len("camera_"):]
        if name not in cameras:
            raise ValueError(f"未知相机 {name!r}；可用：{cameras}")
        return name

    def _fresh_frame(self, camera):
        """Latest frame for ``camera`` as ``((jpeg, age), None)`` or ``(None, error)``."""
        jpeg, age, _seq = self.nodes.latest_frame(f"camera_{camera}")
        if not jpeg:
            return None, {"ok": False, "code": "NO_FRAME",
                          "message": f"{camera} 还没有收到任何帧"}
        if age is None or age > self._max_age:
            return None, {"ok": False, "code": "STALE_FRAME",
                          "age_s": None if age is None else round(age, 3),
                          "message": (f"{camera} 的最新帧已超过 {self._max_age:g}s，"
                                      f"拒绝把它当成当前画面")}
        return (jpeg, age), None

    def _next_frame(self, camera, after_sequence, timeout_s):
        """Block until a frame newer than ``after_sequence`` arrives."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            jpeg, age, sequence = self.nodes.latest_frame(f"camera_{camera}")
            if (jpeg and age is not None and age <= self._max_age
                    and (after_sequence is None or sequence > after_sequence)):
                return jpeg, sequence
            time.sleep(0.005)
        raise RuntimeError(f"{camera} 在 {timeout_s:.2f}s 内没有新帧（相机停了吗？）")

    @staticmethod
    def _terminate(process):
        if process is None:
            return
        try:
            if process.stdin and not process.stdin.closed:
                process.stdin.close()
        except Exception:
            pass
        try:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
        except Exception:
            try:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
            except Exception:
                pass

    # -- actions -----------------------------------------------------------

    def _capture_photo(self, args):
        camera = self._resolve_camera(args)
        frame, error = self._fresh_frame(camera)
        if error:
            return error
        jpeg, age = frame
        self._photos_dir.mkdir(parents=True, exist_ok=True)
        # Millisecond stamps collide under concurrent captures, and a shared
        # .part name would let one request replace another's bytes. The uuid
        # makes both the temp name and the final path unique per call.
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        path = self._photos_dir / f"photo_{stamp}_{uuid4().hex[:8]}.jpg"
        # Write beside the target then rename: a reader must never see half a file.
        partial = path.with_name(path.name + ".part")
        partial.write_bytes(jpeg)
        os.replace(partial, path)
        return {"ok": True, "media_type": "photo", "file_path": str(path),
                "bytes": len(jpeg), "age_s": round(age, 3), "camera": camera,
                "captured_at": datetime.now().isoformat(timespec="seconds")}

    def _record_video(self, args):
        camera = self._resolve_camera(args)
        requested = args.get("duration_s", 5)
        if isinstance(requested, bool) or not isinstance(requested, int):
            return {"ok": False, "code": "INVALID_DURATION", "message": "duration_s must be an integer"}
        if not 1 <= requested <= self._max_duration_s:
            return {"ok": False, "code": "INVALID_DURATION",
                    "message": f"duration_s must be between 1 and {self._max_duration_s}"}
        if shutil.which("ffmpeg") is None:
            return {"ok": False, "code": "ENCODER_UNAVAILABLE",
                    "message": "ffmpeg 不在镜像里，无法录制视频"}

        frame, error = self._fresh_frame(camera)
        if error:
            return error
        self._videos_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        path = self._videos_dir / f"video_{stamp}_{uuid4().hex[:8]}.mp4"
        action_id = f"vision_capture_record_video_{int(time.time() * 1000)}"
        active = {"action_id": action_id, "camera": camera, "duration_s": requested,
                  "path": str(path), "frames": 0, "started_at": time.time(),
                  "cancel": threading.Event(), "thread": None, "process": None}
        thread = threading.Thread(target=self._run_recording, args=(active,),
                                  daemon=True, name="a3-vision-capture")
        active["thread"] = thread
        # Admission, slot assignment and thread start are ONE critical section.
        # Checking _active and assigning it in separate acquisitions lets two
        # concurrent record_video calls each find the slot free and each start
        # an encoder -- then only one of them is ever visible to stop/info.
        with self._recording_lock:
            if self._active is not None:
                return {"ok": False, "code": "RECORD_IN_PROGRESS",
                        "message": "已经有一段视频在录制",
                        "action_id": self._active["action_id"]}
            self._active = active
            thread.start()
        return {"ok": True, "state": "queued", "action_id": action_id,
                "media_type": "video", "file_path": str(path),
                "duration_s": requested, "camera": camera}

    def _run_recording(self, active):
        camera, cancel = active["camera"], active["cancel"]
        process, status, result = None, "completed", None
        try:
            _jpeg, _age, sequence = self.nodes.latest_frame(f"camera_{camera}")
            process = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "mjpeg", "-r", str(self._fps),
                 "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", active["path"]],
                stdin=subprocess.PIPE, stderr=subprocess.PIPE)
            # stop() must be able to terminate an encoder blocked in write().
            active["process"] = process
            frames, tick = 0, 1.0 / self._fps
            deadline = time.monotonic() + active["duration_s"]
            while time.monotonic() < deadline and not cancel.is_set():
                tick_started = time.monotonic()
                jpeg, sequence = self._next_frame(
                    camera, sequence, timeout_s=max(0.25, 2.0 * tick))
                process.stdin.write(jpeg)
                frames += 1
                active["frames"] = frames
                # Pace the encoder.  ffmpeg is told the input is "-r fps", so the
                # NUMBER of frames written is the clip length: feeding a 30 Hz
                # camera unpaced turns a 5 s request into a 10 s video, and a
                # 5 Hz camera into a 1.7 s one.  Q5 paces for the same reason.
                remaining = tick - (time.monotonic() - tick_started)
                if remaining > 0:
                    time.sleep(min(remaining, max(0.0, deadline - time.monotonic())))
            process.stdin.close()
            stderr = process.stderr.read().decode("utf-8", "replace")
            if process.wait(timeout=10) != 0 or not Path(active["path"]).exists():
                raise RuntimeError(stderr.strip() or "ffmpeg 没有产出 MP4")
            if cancel.is_set():
                status = "cancelled"
                result = {"ok": False, "code": "RECORD_CANCELLED", "media_type": "video",
                          "file_path": active["path"], "frames": frames,
                          "message": "录制被停止"}
            else:
                result = {"ok": True, "media_type": "video", "file_path": active["path"],
                          "recorded_duration_s": active["duration_s"], "frames": frames,
                          "captured_at": datetime.now().isoformat(timespec="seconds")}
        except Exception as exc:
            # stop() terminates the encoder, which surfaces here as a broken
            # pipe.  Calling that RECORD_FAILED would blame the camera for a
            # cancellation the caller asked for.
            if cancel.is_set():
                status = "cancelled"
                result = {"ok": False, "code": "RECORD_CANCELLED", "media_type": "video",
                          "file_path": active.get("path"), "frames": active.get("frames", 0),
                          "message": f"录制被停止：{exc}"}
            else:
                status = "error"
                result = {"ok": False, "code": "RECORD_FAILED", "message": str(exc),
                          "file_path": active.get("path"), "frames": active.get("frames", 0)}
            self._terminate(process)
        finally:
            with self._recording_lock:
                if self._active is active:
                    self._active = None
            if self._acp_notify is not None:
                try:
                    self._acp_notify(active["action_id"], status, result or {}, CARD)
                except Exception as exc:
                    print(f"[{CARD}] ACP notify failed: {exc}", flush=True)

    def _stop_recording(self):
        with self._recording_lock:
            active = self._active
        if active is None:
            return {"state": "idle", "message": "没有正在进行的录制"}
        active["cancel"].set()
        # Terminate the encoder as well as the worker: a worker blocked inside
        # stdin.write() would otherwise outlive the stop and keep writing after
        # a second recording had been admitted.
        self._terminate(active.get("process"))
        thread = active.get("thread")
        if thread is not None:
            thread.join(timeout=5.0)
        # The slot is released by the worker's own finally, not here.  Until the
        # terminal ACP has been posted, admitting another recording would mean
        # two live encoders and two completions for one card.
        finished = self._active is not active
        return {"ok": True, "state": "idle" if finished else "stopping",
                "action_id": active["action_id"], "file_path": active.get("path"),
                "frames": active.get("frames", 0),
                "message": "录制已停止" if finished else "编码器仍在退出，稍后用 info 再查"}

    def _list_cameras(self):
        cameras = []
        for camera in self._cameras():
            jpeg, age, _seq = self.nodes.latest_frame(f"camera_{camera}")
            fresh = bool(jpeg) and age is not None and age <= self._max_age
            cameras.append({"camera": camera, "has_frame": bool(jpeg),
                            "age_s": None if age is None else round(age, 3),
                            "fresh": fresh})
        return {"ok": bool(cameras), "cameras": cameras}

    def _info(self):
        with self._recording_lock:
            active = dict(self._active) if self._active else None
        if active:
            active.pop("cancel", None)
            active.pop("thread", None)
        return {"ok": True, "output_dir": str(self._output_dir),
                "photos_dir": str(self._photos_dir), "videos_dir": str(self._videos_dir),
                "fps": self._fps, "max_duration_s": self._max_duration_s,
                "max_frame_age_s": self._max_age, "cameras": self._cameras(),
                "ffmpeg": shutil.which("ffmpeg") is not None,
                "active_recording": active}

    # -- MCP ---------------------------------------------------------------

    def get_tool(self):
        cameras = self._cameras()
        camera_prop = {"type": "string",
                       "description": "相机名，与 camera 卡片的 stream 参数同名"}
        if cameras:
            camera_prop["enum"] = cameras
        schema = action_schema(ACTIONS, {
            "camera": camera_prop,
            "duration_s": {"type": "integer", "minimum": 1, "maximum": self._max_duration_s,
                           "default": min(5, self._max_duration_s),
                           "description": f"录制时长（秒），1–{self._max_duration_s}，默认 5"},
        })
        schema["x-completion"] = {"actions": ["record_video"],
                                  "timeout": self._max_duration_s + 15}
        return tool(CARD, "actuator", DESCRIPTION, schema)

    def dispatch(self, action, args):
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self._stop_recording()
            if action == "capture_photo":
                return self._capture_photo(args or {})
            if action == "record_video":
                return self._record_video(args or {})
            if action == "list_cameras":
                return self._list_cameras()
            if action == "info":
                return self._info()
        except ValueError as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "message": str(exc)}
        return None


def make_vision_capture_plugin(nodes, plugin_config=None, acp_notify=None):
    return VisionCapturePlugin(nodes, plugin_config, acp_notify)
