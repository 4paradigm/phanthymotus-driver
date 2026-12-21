"""External USB microphone and USB/UVC camera plugins (multiInstance) for Omni.

Follows the unitree/g1 and unitree/r1 ext_devices contract:
  * `ext_mic` (multiInstance=True): captures from USB ALSA mic, resamples to
    16 kHz mono S16_LE, accumulates chunks to >= 1024 bytes (512 samples) before
    publishing `audio_msgs/AudioChunk` (`format="audio/pcm-16k"`) for ASR VAD.
  * `ext_camera` (multiInstance=True): enumerates V4L2 UVC capture devices,
    explicitly excluding Tegra `cam_gmsl` placeholder VI nodes and RealSense
    metadata nodes, publishing `sensor_msgs/CompressedImage` (`image/jpeg`).
  * Canvas `instance_id` hyphens are sanitized (`-` -> `_`) before embedding in
    ROS 2 topic names.
"""
from __future__ import annotations

import array as _array
import glob
import os
import re
import subprocess
import threading
import time
from typing import Any

import numpy as np


TARGET_PCM_BYTES = 1024  # 512 int16 samples @ 16 kHz mono (ASR VAD minimum)


def _sanitize_instance_id(instance_id: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_]", "_", str(instance_id or "default").replace("-", "_"))
    return cleaned or "default"


def enumerate_ext_mics() -> list[dict]:
    """Enumerate external USB capture devices via `arecord -l`."""
    devices: list[dict] = []
    try:
        output = subprocess.check_output(
            ["arecord", "-l"], text=True, timeout=4, stderr=subprocess.DEVNULL
        )
    except Exception:
        return devices

    for line in output.splitlines():
        if not line.startswith("card "):
            continue
        low = line.lower()
        if any(skip in low for skip in ("ape", "tegra", "hda", "realsense", "intel")):
            continue
        try:
            card_num = int(line.split(":")[0].split()[1])
            dev_num = int(line.split("device")[1].split(":")[0].strip())
            desc = line.split("[")[1].split("]")[0] if "[" in line else f"card{card_num}"
        except (IndexError, ValueError):
            continue
        devices.append({
            "index": card_num,
            "device_num": dev_num,
            "alsa_id": f"plughw:{card_num},{dev_num}",
            "name": desc,
        })
    return devices


def enumerate_ext_cameras() -> list[dict]:
    """Enumerate external USB/UVC V4L2 capture cameras (excluding Tegra GMSL placeholders)."""
    devices: list[dict] = []
    for path in sorted(glob.glob("/dev/video*")):
        try:
            info = subprocess.check_output(
                ["v4l2-ctl", "-d", path, "--info"],
                text=True,
                timeout=2,
                stderr=subprocess.DEVNULL,
                env={**os.environ, "LC_ALL": "C"},
            )
        except Exception:
            continue
        low = info.lower()
        # Exclude Tegra GMSL static VI nodes (verified inactive on omni-87) and RealSense
        if any(skip in low for skip in ("tegra-video", "cam_gmsl", "realsense")):
            continue
        if "video capture" not in low:
            continue
        name = path
        for line in info.splitlines():
            if "Card type" in line:
                name = line.split(":", 1)[-1].strip()
                break
        devices.append({"path": path, "name": name})
    return devices


class ExtMicPlugin:
    PREFIX = "ext_mic"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._lock = threading.RLock()
        self._instances: dict[str, dict[str, Any]] = {}

    def _topic_for(self, instance_id: str) -> str:
        safe = _sanitize_instance_id(instance_id)
        return f"/{self._namespace}/ext_mic/{safe}/audio"

    def get_tool(self) -> dict:
        mics = enumerate_ext_mics()
        choices = [{"const": m["alsa_id"], "title": f"{m['name']} ({m['alsa_id']})"} for m in mics]
        device_prop: dict[str, Any] = {
            "type": "string",
            "format": "audio-input-device",
            "scope": "instance",
            "description": "外接 USB 麦克风 ALSA 设备（如 plughw:0,0）",
        }
        if choices:
            device_prop["oneOf"] = choices
        return {
            "name": "ext_mic",
            "type": "sensor",
            "multiInstance": True,
            "description": "外接 USB 麦克风音频流（16kHz mono PCM，每包 ≥1024B，兼容 Perception ASR）",
            "inputSchema": {"type": "object", "properties": {}},
            "configSchema": {
                "type": "object",
                "properties": {
                    "device": device_prop,
                },
            },
            "topic_out": [{"topic": self._topic_for("default"), "format": "audio/pcm-16k"}],
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self._lock:
            ids = list(self._instances.keys())
        for iid in ids:
            self._stop_instance(iid)

    def _stop_instance(self, instance_id: str) -> None:
        with self._lock:
            inst = self._instances.pop(instance_id, None)
        if not inst:
            return
        inst["stop"].set()
        proc = inst.get("proc")
        if proc is not None:
            try:
                proc.terminate()
                proc.wait(timeout=0.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        t = inst.get("thread")
        if t is not None:
            t.join(timeout=1.0)
        node = inst.get("node")
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(node)
                node.destroy_node()
            except Exception:
                pass

    def _capture_loop(self, inst: dict[str, Any]) -> None:
        from audio_msgs.msg import AudioChunk

        device = inst["device"]
        stop_ev: threading.Event = inst["stop"]
        pub = inst["pub"]
        buf = bytearray()

        try:
            proc = subprocess.Popen(
                [
                    "arecord", "-q", "-D", device,
                    "-f", "S16_LE", "-r", "16000", "-c", "1", "-t", "raw",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
            )
            inst["proc"] = proc
            assert proc.stdout is not None
            while not stop_ev.is_set():
                data = proc.stdout.read(TARGET_PCM_BYTES)
                if not data:
                    break
                buf += data
                while len(buf) >= TARGET_PCM_BYTES:
                    chunk = bytes(buf[:TARGET_PCM_BYTES])
                    del buf[:TARGET_PCM_BYTES]
                    if pub is not None:
                        msg = AudioChunk()
                        msg.format = "audio/pcm-16k"
                        msg.data = _array.array("B", chunk)
                        pub.publish(msg)
                        inst["chunks"] += 1
        except Exception as exc:
            inst["error"] = str(exc)

    def dispatch(self, action: str, args: dict) -> dict | None:
        instance_id = str(args.get("instance_id") or "default")
        topic = self._topic_for(instance_id)

        if action == "info":
            with self._lock:
                inst = self._instances.get(instance_id)
            return {
                "state": "running" if inst is not None else "idle",
                "topic_out": [{"topic": topic, "format": "audio/pcm-16k"}],
                "available_devices": enumerate_ext_mics(),
                "device": inst["device"] if inst else None,
                "chunks": inst["chunks"] if inst else 0,
                "error": inst.get("error") if inst else None,
            }

        if action == "stop":
            self._stop_instance(instance_id)
            return {"state": "idle"}

        if action == "start":
            device = str(args.get("device") or "").strip()
            if not device:
                mics = enumerate_ext_mics()
                if not mics:
                    return {"error": "No external USB microphone detected", "state": "idle"}
                device = mics[0]["alsa_id"]

            self._stop_instance(instance_id)
            pub = None
            node = None
            if self._ros2 is not None:
                from audio_msgs.msg import AudioChunk
                from rclpy.node import Node
                from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=50,
                    durability=DurabilityPolicy.VOLATILE,
                )
                safe = _sanitize_instance_id(instance_id)
                node = Node(f"omni_ext_mic_{safe}", context=self._ros2.ctx_core)
                self._ros2.executor_core.add_node(node)
                pub = node.create_publisher(AudioChunk, topic, qos)

            inst = {
                "device": device,
                "topic": topic,
                "node": node,
                "pub": pub,
                "stop": threading.Event(),
                "proc": None,
                "chunks": 0,
                "error": None,
            }
            t = threading.Thread(target=self._capture_loop, args=(inst,), daemon=True, name=f"ext_mic_{instance_id}")
            inst["thread"] = t
            with self._lock:
                self._instances[instance_id] = inst
            t.start()
            return {"state": "running", "device": device, "topic_out": [{"topic": topic, "format": "audio/pcm-16k"}]}

        return None


class ExtCameraPlugin:
    PREFIX = "ext_camera"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._jpeg_quality = int(self._cfg.get("jpeg_quality", 80))
        self._lock = threading.RLock()
        self._instances: dict[str, dict[str, Any]] = {}

    def _topic_for(self, instance_id: str) -> str:
        safe = _sanitize_instance_id(instance_id)
        return f"/{self._namespace}/ext_camera/{safe}/rgb"

    def get_tool(self) -> dict:
        cams = enumerate_ext_cameras()
        choices = [{"const": c["path"], "title": f"{c['name']} ({c['path']})"} for c in cams]
        dev_prop: dict[str, Any] = {
            "type": "string",
            "scope": "instance",
            "description": "外接 USB/UVC 摄像头路径（如 /dev/video8）",
        }
        if choices:
            dev_prop["oneOf"] = choices
        return {
            "name": "ext_camera",
            "type": "sensor",
            "multiInstance": True,
            "description": "外接 USB/UVC 摄像头多实例图像流（image/jpeg）",
            "inputSchema": {"type": "object", "properties": {}},
            "configSchema": {
                "type": "object",
                "properties": {
                    "device": dev_prop,
                    "fps": {"type": "number", "default": 15, "scope": "instance", "description": "采集帧率"},
                },
            },
            "topic_out": [{"topic": self._topic_for("default"), "format": "image/jpeg"}],
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self._lock:
            ids = list(self._instances.keys())
        for iid in ids:
            self._stop_instance(iid)

    def _stop_instance(self, instance_id: str) -> None:
        with self._lock:
            inst = self._instances.pop(instance_id, None)
        if not inst:
            return
        inst["stop"].set()
        t = inst.get("thread")
        if t is not None:
            t.join(timeout=1.5)
        node = inst.get("node")
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(node)
                node.destroy_node()
            except Exception:
                pass

    def _capture_loop(self, inst: dict[str, Any]) -> None:
        import cv2
        from sensor_msgs.msg import CompressedImage

        cap = cv2.VideoCapture(inst["device"], cv2.CAP_V4L2)
        if not cap.isOpened():
            inst["error"] = f"Failed to open {inst['device']}"
            return
        interval = 1.0 / max(1.0, min(30.0, float(inst["fps"])))
        stop_ev: threading.Event = inst["stop"]
        pub = inst["pub"]
        try:
            while not stop_ev.is_set():
                t0 = time.monotonic()
                ok, frame = cap.read()
                if not ok or frame is None:
                    time.sleep(0.05)
                    continue
                enc_ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
                if enc_ok and pub is not None:
                    msg = CompressedImage()
                    msg.format = "jpeg"
                    msg.data = _array.array("B", np.asarray(buf, dtype=np.uint8).tobytes())
                    pub.publish(msg)
                    inst["frames"] += 1
                elapsed = time.monotonic() - t0
                if elapsed < interval:
                    stop_ev.wait(interval - elapsed)
        except Exception as exc:
            inst["error"] = str(exc)
        finally:
            cap.release()

    def dispatch(self, action: str, args: dict) -> dict | None:
        instance_id = str(args.get("instance_id") or "default")
        topic = self._topic_for(instance_id)

        if action == "info":
            with self._lock:
                inst = self._instances.get(instance_id)
            return {
                "state": "running" if inst is not None else "idle",
                "topic_out": [{"topic": topic, "format": "image/jpeg"}],
                "available_devices": enumerate_ext_cameras(),
                "device": inst["device"] if inst else None,
                "frames": inst["frames"] if inst else 0,
                "error": inst.get("error") if inst else None,
            }

        if action == "stop":
            self._stop_instance(instance_id)
            return {"state": "idle"}

        if action == "start":
            device = str(args.get("device") or "").strip()
            if not device:
                cams = enumerate_ext_cameras()
                if not cams:
                    return {"error": "No external USB/UVC camera detected", "state": "idle"}
                device = cams[0]["path"]
            fps = float(args.get("fps") or 15.0)
            self._stop_instance(instance_id)

            pub = None
            node = None
            if self._ros2 is not None:
                from rclpy.node import Node
                from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
                from sensor_msgs.msg import CompressedImage

                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=5,
                    durability=DurabilityPolicy.VOLATILE,
                )
                safe = _sanitize_instance_id(instance_id)
                node = Node(f"omni_ext_cam_{safe}", context=self._ros2.ctx_core)
                self._ros2.executor_core.add_node(node)
                pub = node.create_publisher(CompressedImage, topic, qos)

            inst = {
                "device": device,
                "fps": fps,
                "topic": topic,
                "node": node,
                "pub": pub,
                "stop": threading.Event(),
                "frames": 0,
                "error": None,
            }
            t = threading.Thread(target=self._capture_loop, args=(inst,), daemon=True, name=f"ext_cam_{instance_id}")
            inst["thread"] = t
            with self._lock:
                self._instances[instance_id] = inst
            t.start()
            return {"state": "running", "device": device, "topic_out": [{"topic": topic, "format": "image/jpeg"}]}

        return None
