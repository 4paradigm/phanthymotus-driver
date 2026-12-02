"""Persist the newest JPEG from a running Helios camera_rgb card."""

from __future__ import annotations

import threading
import time
from datetime import datetime
from pathlib import Path

from common.vendor_runtime import action_schema, tool
from .camera_capture import SOURCES
from .feedback import positive_number


class HeliosVisionCapture:
    PREFIX = "vision_capture"

    def __init__(self, config, namespace="rokae_helios", camera_plugin=None):
        cfg = config.get("vision_capture") or {}
        if not isinstance(cfg, dict):
            raise ValueError("vision_capture config must be a mapping")
        output_dir = cfg.get("output_dir", "/opt/phanthy-motus/data/vision_capture")
        if not isinstance(output_dir, str) or not output_dir.strip():
            raise ValueError("vision_capture.output_dir must be a non-empty string")
        camera = cfg.get("camera", "chest_rgb")
        if not isinstance(camera, str) or camera not in SOURCES:
            raise ValueError("vision_capture.camera must be one of the Helios RGB sources")
        self._camera = camera_plugin
        self._namespace = namespace
        self._output_dir = Path(output_dir).expanduser()
        self._max_frame_age_s = positive_number(
            cfg.get("max_frame_age_s", 1.0), "vision_capture.max_frame_age_s")
        self._default_camera = camera
        self._lock = threading.Lock()
        self._photo_sequence = 0
        self._last_capture = None

    def get_tools(self):
        return [tool(
            self.PREFIX, "actuator",
            "Helios 上半身相机拍照：从正在运行的 camera_rgb 卡片抓取最新一帧并保存为 JPEG。"
            "需要同一路相机的 camera_rgb 卡片处于运行状态；不控制机器人运动。",
            action_schema(
                {
                    "start": ([], "检查相机是否就绪；不会打开相机。"),
                    "capture_photo": (["camera"], "把所选相机的最新一帧保存为 JPEG。"),
                    "info": ([], "查看输出目录、可用/活跃相机和最新帧状态。"),
                    "stop": ([], "释放卡片状态；不会停止 camera_rgb。"),
                },
                {
                    "camera": {
                        "type": "string", "enum": list(SOURCES),
                        "default": self._default_camera,
                        "description": "要抓取的上半身相机；需与运行中的 camera_rgb 卡片一致",
                    },
                },
            ),
        )]

    def start(self):
        if self._camera is None:
            return {"state": "error", "code": "PRECONDITION_FAILED",
                    "message": "vision_capture requires a camera_rgb card"}
        return {"state": "ready"}

    def stop(self):
        return {"ok": True, "state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "info":
            return self._info()
        if action == "capture_photo":
            return self._capture_photo(args)
        if action == "stop":
            return self.stop()
        return None

    def _resolve_camera(self, args):
        camera = args.get("camera", self._default_camera)
        if not isinstance(camera, str) or camera not in SOURCES:
            raise ValueError(f"unknown Helios camera: {camera!r}")
        return camera

    def _frame(self, camera):
        if self._camera is None:
            raise RuntimeError("vision_capture requires a camera_rgb card")
        active = self._camera.active_sources()
        if camera not in active:
            raise RuntimeError(
                f"camera_rgb is not running for {camera}; active: {', '.join(active) or 'none'}")
        latest = self._camera.latest_jpeg(camera)
        if latest is None or not latest.get("data"):
            raise RuntimeError(f"No frame has arrived yet for {camera}")
        age = max(0.0, time.monotonic() - latest["received_monotonic"])
        if age > self._max_frame_age_s:
            raise RuntimeError(
                f"Latest {camera} frame is stale ({age:.2f}s > {self._max_frame_age_s:.2f}s)")
        return latest, age

    def _info(self):
        active = self._camera.active_sources() if self._camera is not None else []
        frames = {}
        now = time.monotonic()
        for source in active:
            latest = self._camera.latest_jpeg(source)
            if latest is None:
                continue
            age = max(0.0, now - latest["received_monotonic"])
            frames[source] = {
                "sequence": latest["sequence"],
                "age_s": round(age, 3),
                "fresh": age <= self._max_frame_age_s,
                "bytes": len(latest["data"]),
            }
        with self._lock:
            last = None if self._last_capture is None else dict(self._last_capture)
        result = {
            "ok": self._camera is not None,
            "state": ("error" if self._camera is None else
                      "ready" if active else "waiting_for_camera"),
            "output_dir": str(self._output_dir),
            "photos_dir": str(self._output_dir / "photos"),
            "default_camera": self._default_camera,
            "available_cameras": list(SOURCES),
            "active_cameras": active,
            "frames": frames,
            "max_frame_age_s": self._max_frame_age_s,
            "last_capture": last,
            "requires": "camera_rgb card running for the selected camera",
        }
        if self._camera is None:
            result.update({"code": "PRECONDITION_FAILED",
                           "message": "vision_capture requires a camera_rgb card"})
        return result

    def _capture_photo(self, args):
        if self._camera is None:
            return {"ok": False, "code": "PRECONDITION_FAILED",
                    "message": "vision_capture requires a camera_rgb card"}
        try:
            camera = self._resolve_camera(args)
        except ValueError as exc:
            return {"ok": False, "code": "INVALID_CAMERA", "message": str(exc)}
        path = None
        try:
            frame, age = self._frame(camera)
            directory = self._output_dir / "photos"
            directory.mkdir(parents=True, exist_ok=True)
            with self._lock:
                self._photo_sequence += 1
                sequence = self._photo_sequence
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = directory / f"IMG_{stamp}_{camera}_{sequence:04d}.jpg"
            with path.open("xb") as output:
                output.write(frame["data"])
            captured_at = datetime.now().astimezone().isoformat(timespec="seconds")
            result = {
                "ok": True, "media_type": "photo", "camera": camera,
                "file_path": str(path), "captured_at": captured_at,
                "frame_age_s": round(age, 3),
                "frame_sequence": frame["sequence"],
                "bytes": len(frame["data"]),
            }
            with self._lock:
                self._last_capture = {key: result[key] for key in (
                    "file_path", "camera", "captured_at", "frame_age_s", "bytes")}
            return result
        except Exception as exc:
            if path is not None:
                try:
                    path.unlink(missing_ok=True)
                except OSError as cleanup:
                    print(f"[vision_capture] could not remove partial file {path}: {cleanup}",
                          flush=True)
            return {"ok": False, "code": "CAPTURE_FAILED", "message": str(exc)}
