"""External USB microphone and USB/UVC camera plugins (multiInstance) for Omni.

Follows the unitree/g1, unitree/r1, and README_dev.md `x-options-action` contracts:
  * `ext_mic` (multiInstance=True): selectable ALSA input device (`device` oneOf +
    `x-options-action: "detect"`), per-instance `config` caching merged in `start`,
    captures 16 kHz mono S16_LE PCM, accumulates chunks to >= 1024 bytes (512 samples)
    before publishing `audio_msgs/AudioChunk` (`format="audio/pcm-16k"`) for ASR VAD.
  * `ext_camera` (multiInstance=True): selectable V4L2 UVC device (`device_path`
    oneOf + `x-options-action: "detect"`), `resolution`, `pixel_format` (FourCC),
    `fps`, and optional `include_gmsl` toggle (default False, excluding inactive Tegra
    `cam_gmsl` VI nodes and Intel RealSense nodes owned by built-in `camera_rgb`/
    `camera_depth`), per-instance `config` caching merged in `start`, publishing
    `sensor_msgs/CompressedImage` (`image/jpeg`).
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


from audio_devices import _is_hub_audio_line

TARGET_PCM_BYTES = 1024  # 512 int16 samples @ 16 kHz mono (ASR VAD minimum)
_FOURCC_PRIORITY = ("MJPG", "H264", "YUYV")
_DEFAULT_RESOLUTIONS = ("640x480", "1280x720", "1920x1080")


def _sanitize_instance_id(instance_id: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_]", "_", str(instance_id or "default").replace("-", "_"))
    return cleaned or "default"


def _is_hub_digital_audio(desc: str) -> bool:
    low = (desc or "").lower()
    return _is_hub_audio_line(low) or ("usb2" in low and "hub" in low)


def enumerate_ext_mics() -> list[dict[str, Any]]:
    """Enumerate external USB capture devices via `arecord -l`."""
    devices: list[dict[str, Any]] = []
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
        entry: dict[str, Any] = {
            "index": card_num,
            "device_num": dev_num,
            "alsa_id": f"plughw:{card_num},{dev_num}",
            "name": desc,
        }
        if _is_hub_digital_audio(desc):
            entry["warning"] = "hub_digital_interface"
        devices.append(entry)
    return devices


def _resolution_sort_key(res: str) -> tuple[int, int]:
    try:
        w, h = res.lower().split("x", 1)
        return (int(w), int(h))
    except Exception:
        return (0, 0)


def enumerate_ext_cameras(*, include_gmsl: bool = False) -> list[dict[str, Any]]:
    """Enumerate external USB/UVC V4L2 capture cameras.

    Always excludes Intel RealSense nodes (owned by built-in `camera_rgb`/
    `camera_depth`) and non-capture metadata nodes. Excludes Tegra `cam_gmsl`
    static VI nodes unless `include_gmsl=True`.
    """
    devices: list[dict[str, Any]] = []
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
        if "realsense" in low or "intel(r) realsense" in low:
            continue
        is_gmsl = "tegra-video" in low or "cam_gmsl" in low
        if is_gmsl and not include_gmsl:
            continue
        if "video capture" not in low:
            continue

        name = path
        for line in info.splitlines():
            if "Card type" in line:
                name = line.split(":", 1)[-1].strip()
                break

        formats: list[str] = []
        resolutions: list[str] = []
        fmt_probe_ok = False
        try:
            fmt_out = subprocess.check_output(
                ["v4l2-ctl", "-d", path, "--list-formats-ext"],
                text=True,
                timeout=2,
                stderr=subprocess.DEVNULL,
                env={**os.environ, "LC_ALL": "C"},
            )
            fmt_probe_ok = True
            for fcc in re.findall(r"'\s*([A-Z0-9]{4})\s*'", fmt_out):
                if fcc not in formats:
                    formats.append(fcc)
            for line in fmt_out.splitlines():
                m = re.search(r"Size:\s*Discrete\s+(\d+x\d+)", line)
                if m and m.group(1) not in resolutions:
                    resolutions.append(m.group(1))
        except Exception:
            pass

        # Secondary metadata interfaces return 0 formats when probed — skip them
        if fmt_probe_ok and not formats and not is_gmsl:
            continue

        resolutions.sort(key=_resolution_sort_key)
        devices.append({
            "path": path,
            "name": f"{name} [GMSL/VI]" if is_gmsl else name,
            "formats": formats,
            "resolutions": resolutions,
            "is_gmsl": is_gmsl,
        })
    return devices


# ── External USB Microphone ──────────────────────────────────────────────────

# ── Shared Multi-Instance External Peripheral Lifecycle ──────────────────────

class _BaseExtDevicePlugin:
    """Shared instance-config, ROS publisher, and fail-fast startup lifecycle."""

    PREFIX: str = ""
    TOPIC_SUFFIX: str = ""
    JOIN_TIMEOUT_S: float = 1.0

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._lock = threading.RLock()
        self._instances: dict[str, dict[str, Any]] = {}
        self._instance_configs: dict[str, dict[str, Any]] = {}
        self._available_devices: list[dict[str, Any]] = []

    def _topic_for(self, instance_id: str) -> str:
        safe = _sanitize_instance_id(instance_id)
        return f"/{self._namespace}/{self.PREFIX}/{safe}/{self.TOPIC_SUFFIX}"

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
            t.join(timeout=self.JOIN_TIMEOUT_S)
        node = inst.get("node")
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(node)
                node.destroy_node()
            except Exception:
                pass

    def _save_instance_config(
        self, instance_id: str, args: dict, *, alias: tuple[str, str] | None = None,
    ) -> dict[str, Any]:
        cfg = {k: v for k, v in args.items() if k not in ("action", "instance_id", "_tool_name")}
        if alias is not None:
            old_k, new_k = alias
            if old_k in cfg and not cfg.get(new_k):
                cfg[new_k] = cfg[old_k]
        with self._lock:
            self._instance_configs[instance_id] = cfg
        return {
            "ok": True,
            "configured": True,
            "adapter_ok": True,
            "instance_id": instance_id,
            "config": cfg,
        }

    def _merge_start_args(self, instance_id: str, args: dict) -> dict[str, Any]:
        with self._lock:
            cached = dict(self._instance_configs.get(instance_id) or {})
        return {
            **cached,
            **{
                k: v for k, v in args.items()
                if k not in ("action", "instance_id", "_tool_name") and v not in (None, "")
            },
        }

    def _create_core_publisher(
        self, node_prefix: str, instance_id: str, topic: str, msg_cls: Any, depth: int,
    ) -> tuple[Any, Any]:
        if self._ros2 is None:
            return None, None
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
            durability=DurabilityPolicy.VOLATILE,
        )
        safe = _sanitize_instance_id(instance_id)
        node = Node(f"{node_prefix}_{safe}", context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(node)
        return node, node.create_publisher(msg_cls, topic, qos)

    def _launch_and_wait_open(
        self,
        instance_id: str,
        inst: dict[str, Any],
        *,
        thread_name: str,
        open_timeout: float,
        device_label: str,
    ) -> str | None:
        """Start capture thread and wait until device reports opened; returns error string or None."""
        t = threading.Thread(target=self._capture_loop, args=(inst,), daemon=True, name=thread_name)
        inst["thread"] = t
        with self._lock:
            self._instances[instance_id] = inst
        t.start()
        ready = inst["ready"].wait(timeout=open_timeout)
        if not ready or not inst["opened"] or inst["error"]:
            err = inst["error"] or f"Timed out opening {device_label}"
            self._stop_instance(instance_id)
            return err
        return None


class ExtMicPlugin(_BaseExtDevicePlugin):
    PREFIX = "ext_mic"
    TOPIC_SUFFIX = "audio"
    JOIN_TIMEOUT_S = 1.0

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        super().__init__(plugin_config, namespace, ros2)
        self._available_devices = enumerate_ext_mics()

    @staticmethod
    def _build_mic_options(mics: list[dict[str, Any]]) -> tuple[list[dict[str, str]], str]:
        if not mics:
            return (
                [{"const": "", "title": "无可用外接麦克风"}],
                "未检测到外接 USB 麦克风；请插入 USB 麦克风后点击「检测」刷新。",
            )
        choices: list[dict[str, str]] = []
        only_hub = True
        for m in mics:
            title = f"{m['name']} ({m['alsa_id']})"
            if m.get("warning") == "hub_digital_interface":
                title += " [Hub 数字音频口，未接物理麦时仅静音]"
            else:
                only_hub = False
            choices.append({"const": m["alsa_id"], "title": title})

        if only_hub:
            help_text = (
                f"仅检测到 {len(mics)} 个 USB Hub 数字音频口（无内置麦，直接录音可能全零静音）；"
                "请插入外接 USB 麦克风后点击「检测」刷新。"
            )
        else:
            help_text = f"检测到 {len(mics)} 个音频输入设备；插拔 USB 麦克风后可点击「检测」刷新。"
        return choices, help_text

    def get_tool(self) -> dict:
        choices, help_text = self._build_mic_options(self._available_devices)
        return {
            "name": "ext_mic",
            "type": "sensor",
            "multiInstance": True,
            "description": "外接 USB 麦克风音频流（支持可选接口与热插拔检测，16kHz mono PCM，每包 ≥1024B，兼容 Perception ASR）",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info", "detect"],
                        "description": "start / stop / info / detect（刷新外接音频设备列表）",
                    },
                },
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "device": {
                        "type": "string",
                        "title": "音频输入设备",
                        "format": "audio-input-device",
                        "scope": "instance",
                        "oneOf": choices,
                        "x-options-action": "detect",
                        "description": help_text,
                    },
                    "device_name": {
                        "type": "string",
                        "title": "设备备注名称",
                        "scope": "instance",
                        "description": "可选：自定义该外接麦克风实例的显示名称",
                    },
                },
            },
            "topic_out": [{"topic": self._topic_for("default"), "format": "audio/pcm-16k"}],
        }

    def _capture_loop(self, inst: dict[str, Any]) -> None:
        device = inst["device"]
        stop_ev: threading.Event = inst["stop"]
        ready_ev: threading.Event = inst["ready"]
        pub = inst["pub"]
        buf = bytearray()
        audio_chunk_cls = None
        if pub is not None:
            from audio_msgs.msg import AudioChunk
            audio_chunk_cls = AudioChunk

        proc: subprocess.Popen | None = None
        try:
            proc = subprocess.Popen(
                [
                    "arecord", "-q", "-D", device,
                    "-f", "S16_LE", "-r", "16000", "-c", "1", "-t", "raw",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            inst["proc"] = proc
            assert proc.stdout is not None
            first = proc.stdout.read(TARGET_PCM_BYTES)
            if not first:
                err_msg = ""
                try:
                    proc.wait(timeout=0.5)
                    if proc.stderr is not None:
                        err_msg = proc.stderr.read().decode("utf-8", "replace").strip()
                except Exception:
                    pass
                inst["error"] = err_msg or f"Failed to capture audio from {device} (arecord exited)"
                ready_ev.set()
                return

            inst["opened"] = True
            ready_ev.set()
            buf += first

            while not stop_ev.is_set():
                while len(buf) >= TARGET_PCM_BYTES:
                    chunk = bytes(buf[:TARGET_PCM_BYTES])
                    del buf[:TARGET_PCM_BYTES]
                    if pub is not None and audio_chunk_cls is not None:
                        msg = audio_chunk_cls()
                        msg.format = "audio/pcm-16k"
                        msg.data = _array.array("B", chunk)
                        pub.publish(msg)
                        inst["chunks"] += 1
                data = proc.stdout.read(TARGET_PCM_BYTES)
                if not data:
                    if not stop_ev.is_set():
                        inst["error"] = f"Audio stream ended unexpectedly on {device} (device disconnected?)"
                    break
                buf += data
        except Exception as exc:
            inst["error"] = str(exc)
            ready_ev.set()
        finally:
            if proc is not None:
                inst["proc"] = None
                for pipe in (proc.stdout, proc.stderr):
                    if pipe is not None:
                        try:
                            pipe.close()
                        except Exception:
                            pass
                if proc.poll() is None:
                    try:
                        proc.terminate()
                        proc.wait(timeout=0.5)
                    except Exception:
                        try:
                            proc.kill()
                            proc.wait(timeout=0.5)
                        except Exception:
                            pass
                else:
                    try:
                        proc.wait(timeout=0.5)
                    except Exception:
                        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        raw_iid = args.get("instance_id")
        instance_id = str(raw_iid or "default")
        topic = self._topic_for(instance_id)

        if action == "config":
            return self._save_instance_config(instance_id, args, alias=("device_index", "device"))

        if action == "detect":
            mics = enumerate_ext_mics()
            with self._lock:
                self._available_devices = mics
            choices, help_text = self._build_mic_options(mics)
            return {
                "options": {"device": choices},
                "help": {"device": help_text},
                "available_devices": mics,
            }

        if action == "info":
            with self._lock:
                inst = self._instances.get(instance_id)
                saved = dict(self._instance_configs.get(instance_id) or {})
                avail = list(self._available_devices)
                active_ids = [
                    iid for iid, item in self._instances.items()
                    if item.get("thread") is None or item["thread"].is_alive()
                ]
            t = inst.get("thread") if inst else None
            alive = inst is not None and (t is None or t.is_alive())
            state = "running" if alive else ("error" if (inst is not None and inst.get("error")) else "idle")
            return {
                "state": state,
                "topic_out": [{"topic": topic, "format": "audio/pcm-16k"}],
                "available_devices": avail,
                "active_instances": active_ids,
                "configured": saved,
                "device": inst["device"] if inst else saved.get("device"),
                "device_name": inst.get("device_name") if inst else saved.get("device_name", ""),
                "chunks": inst["chunks"] if inst else 0,
                "error": inst.get("error") if inst else None,
            }

        if action == "stop":
            if raw_iid:
                self._stop_instance(instance_id)
            else:
                self.stop()
            return {"state": "idle"}

        if action == "start":
            merged = self._merge_start_args(instance_id, args)
            device = str(merged.get("device") or merged.get("device_index") or "").strip()
            device_name = str(merged.get("device_name") or "").strip()
            mics = enumerate_ext_mics()
            with self._lock:
                self._available_devices = mics

            if not device:
                if not mics:
                    return {"error": "No external USB microphone detected", "state": "idle"}
                preferred = next((m for m in mics if not m.get("warning")), mics[0])
                device = preferred["alsa_id"]
                device_name = device_name or preferred["name"]
            elif not device_name:
                for m in mics:
                    if m["alsa_id"] == device or str(m["index"]) == device:
                        device_name = m["name"]
                        break

            self._stop_instance(instance_id)
            if self._ros2 is not None:
                from audio_msgs.msg import AudioChunk
                node, pub = self._create_core_publisher("omni_ext_mic", instance_id, topic, AudioChunk, depth=50)
            else:
                node, pub = None, None

            inst = {
                "device": device, "device_name": device_name, "topic": topic,
                "node": node, "pub": pub, "stop": threading.Event(), "ready": threading.Event(),
                "opened": False, "proc": None, "chunks": 0, "error": None,
            }
            err = self._launch_and_wait_open(
                instance_id, inst,
                thread_name=f"ext_mic_{instance_id}",
                open_timeout=float(self._cfg.get("open_timeout_s", 2.5)),
                device_label=f"audio input device {device}",
            )
            if err is not None:
                return {"state": "idle", "device": device, "error": err}
            return {
                "state": "running",
                "device": device,
                "device_name": device_name,
                "topic_out": [{"topic": topic, "format": "audio/pcm-16k"}],
            }

        return {"error": f"Unknown ext_mic action: {action!r}"}


# ── External USB / UVC Camera ────────────────────────────────────────────────

class ExtCameraPlugin(_BaseExtDevicePlugin):
    PREFIX = "ext_camera"
    TOPIC_SUFFIX = "rgb"
    JOIN_TIMEOUT_S = 1.5

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        super().__init__(plugin_config, namespace, ros2)
        self._jpeg_quality = int(self._cfg.get("jpeg_quality", 80))
        self._available_devices = enumerate_ext_cameras(include_gmsl=False)

    @staticmethod
    def _build_camera_options(
        cams: list[dict[str, Any]], *, include_gmsl: bool = False
    ) -> tuple[list[dict[str, str]], list[dict[str, str]], list[dict[str, str]], str]:
        if cams:
            dev_options = [
                {"const": c["path"], "title": f"{c['name']} ({c['path']})"}
                for c in cams
            ]
            help_text = (
                f"检测到 {len(cams)} 个可用摄像头接口；插拔 USB 摄像头后可点击「检测」刷新。"
            )
        else:
            dev_options = [{"const": "", "title": "无可用外接摄像头"}]
            help_text = (
                "未检测到外接 USB/UVC 摄像头（已默认过滤未接入的 Tegra GMSL 占位节点与 RealSense）；"
                "请插入 USB 摄像头后点击「检测」刷新。"
                if not include_gmsl
                else "未检测到任何 V4L2 视频采集设备。"
            )

        res_seen: list[str] = []
        fmt_seen: list[str] = []
        for c in cams:
            for r in c.get("resolutions", ()):
                if r not in res_seen:
                    res_seen.append(r)
            for f in c.get("formats", ()):
                if f not in fmt_seen:
                    fmt_seen.append(f)

        res_list = res_seen if res_seen else list(_DEFAULT_RESOLUTIONS)
        res_options = [{"const": r, "title": r} for r in res_list]

        fmt_list = fmt_seen if fmt_seen else ["MJPG", "YUYV"]
        fmt_options = [{"const": "auto", "title": "自动"}] + [
            {"const": f, "title": f} for f in fmt_list
        ]
        return dev_options, res_options, fmt_options, help_text

    def get_tool(self) -> dict:
        dev_options, res_options, fmt_options, help_text = self._build_camera_options(
            self._available_devices
        )
        return {
            "name": "ext_camera",
            "type": "sensor",
            "multiInstance": True,
            "description": "外接 USB/UVC 摄像头多实例图像流（支持接口/分辨率/像素格式/帧率设置与热插拔检测，输出 image/jpeg）",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info", "detect"],
                        "description": "start / stop / info / detect（刷新外接摄像头列表）",
                    },
                },
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "device_path": {
                        "type": "string",
                        "title": "摄像头设备接口",
                        "scope": "instance",
                        "oneOf": dev_options,
                        "x-options-action": "detect",
                        "description": help_text,
                    },
                    "device_name": {
                        "type": "string",
                        "title": "设备备注名称",
                        "scope": "instance",
                        "description": "可选：自定义该外接摄像头实例的显示名称",
                    },
                    "resolution": {
                        "type": "string",
                        "title": "分辨率",
                        "default": "1280x720",
                        "scope": "instance",
                        "oneOf": res_options,
                        "description": "采集分辨率（如 640x480、1280x720、1920x1080）",
                    },
                    "pixel_format": {
                        "type": "string",
                        "title": "像素格式",
                        "default": "auto",
                        "scope": "instance",
                        "oneOf": fmt_options,
                        "description": "V4L2 FourCC 像素格式（auto 优先选择 MJPG）",
                    },
                    "fps": {
                        "type": "integer",
                        "title": "采集帧率",
                        "default": 15,
                        "minimum": 1,
                        "maximum": 30,
                        "scope": "instance",
                        "description": "输出帧率 (1–30 fps)",
                    },
                    "include_gmsl": {
                        "type": "boolean",
                        "title": "包含 Tegra GMSL/VI 节点",
                        "default": False,
                        "scope": "instance",
                        "description": "默认过滤机身未接入的 /dev/video0..7 GMSL 占位节点；若物理接入 GMSL 相机可开启后点击「检测」",
                    },
                },
            },
            "topic_out": [{"topic": self._topic_for("default"), "format": "image/jpeg"}],
        }

    @staticmethod
    def _parse_resolution(resolution: str) -> tuple[int, int]:
        try:
            w, h = str(resolution).lower().split("x", 1)
            wi, hi = int(w), int(h)
            if wi > 0 and hi > 0:
                return wi, hi
        except Exception:
            pass
        return 1280, 720

    @staticmethod
    def _select_fourcc(pixel_format: str, available_formats: list[str]) -> str | None:
        pf = str(pixel_format or "auto").strip().upper()
        if pf and pf != "AUTO" and len(pf) == 4:
            return pf
        for cand in _FOURCC_PRIORITY:
            if cand in available_formats:
                return cand
        return None

    def _capture_loop(self, inst: dict[str, Any]) -> None:
        ready_ev: threading.Event = inst["ready"]
        stop_ev: threading.Event = inst["stop"]
        pub = inst["pub"]
        compressed_cls = None
        if pub is not None:
            from sensor_msgs.msg import CompressedImage
            compressed_cls = CompressedImage

        cap = None
        try:
            import cv2
            cap = cv2.VideoCapture(inst["device_path"], cv2.CAP_V4L2)
            if not cap.isOpened():
                inst["error"] = f"Failed to open {inst['device_path']}"
                ready_ev.set()
                return

            fourcc = self._select_fourcc(inst["pixel_format"], inst.get("available_formats") or [])
            if fourcc:
                try:
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
                except Exception:
                    pass
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(inst["width"]))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(inst["height"]))
            cap.set(cv2.CAP_PROP_FPS, float(inst["fps"]))

            # Verify the device can deliver an initial frame before declaring running
            ok, first_frame = cap.read()
            if not ok or first_frame is None:
                inst["error"] = f"Opened {inst['device_path']} but failed to read initial frame"
                ready_ev.set()
                return

            inst["opened"] = True
            ready_ev.set()

            interval = 1.0 / max(1.0, min(30.0, float(inst["fps"])))
            frame = first_frame
            consec_failures = 0
            while not stop_ev.is_set():
                t0 = time.monotonic()
                if frame is not None:
                    enc_ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
                    if enc_ok and pub is not None and compressed_cls is not None:
                        msg = compressed_cls()
                        msg.format = "jpeg"
                        msg.data = _array.array("B", np.asarray(buf, dtype=np.uint8).tobytes())
                        pub.publish(msg)
                        inst["frames"] += 1
                elapsed = time.monotonic() - t0
                if elapsed < interval:
                    stop_ev.wait(interval - elapsed)
                if stop_ev.is_set():
                    break
                ok, next_frame = cap.read()
                if ok and next_frame is not None:
                    frame = next_frame
                    consec_failures = 0
                else:
                    frame = None
                    consec_failures += 1
                    if consec_failures >= 30 and not stop_ev.is_set():
                        inst["error"] = f"Lost frames from {inst['device_path']} (device disconnected?)"
                        break
                    stop_ev.wait(0.05)
        except Exception as exc:
            inst["error"] = str(exc)
            ready_ev.set()
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        raw_iid = args.get("instance_id")
        instance_id = str(raw_iid or "default")
        topic = self._topic_for(instance_id)

        if action == "config":
            return self._save_instance_config(instance_id, args, alias=("device", "device_path"))

        if action == "detect":
            with self._lock:
                cached = dict(self._instance_configs.get(instance_id) or {})
            include_gmsl = bool(args.get("include_gmsl", cached.get("include_gmsl", False)))
            cams = enumerate_ext_cameras(include_gmsl=include_gmsl)
            with self._lock:
                self._available_devices = cams
            dev_options, res_options, fmt_options, help_text = self._build_camera_options(
                cams, include_gmsl=include_gmsl
            )
            return {
                "options": {
                    "device_path": dev_options,
                    "resolution": res_options,
                    "pixel_format": fmt_options,
                },
                "help": {"device_path": help_text},
                "available_devices": cams,
            }

        if action == "info":
            with self._lock:
                inst = self._instances.get(instance_id)
                saved = dict(self._instance_configs.get(instance_id) or {})
                avail = list(self._available_devices)
                active_ids = [
                    iid for iid, item in self._instances.items()
                    if item.get("thread") is None or item["thread"].is_alive()
                ]
            t = inst.get("thread") if inst else None
            alive = inst is not None and (t is None or t.is_alive())
            state = "running" if alive else ("error" if (inst is not None and inst.get("error")) else "idle")
            return {
                "state": state,
                "topic_out": [{"topic": topic, "format": "image/jpeg"}],
                "available_devices": avail,
                "active_instances": active_ids,
                "configured": saved,
                "device_path": inst["device_path"] if inst else saved.get("device_path"),
                "device_name": inst.get("device_name") if inst else saved.get("device_name", ""),
                "resolution": f"{inst['width']}x{inst['height']}" if inst else saved.get("resolution", "1280x720"),
                "pixel_format": inst["pixel_format"] if inst else saved.get("pixel_format", "auto"),
                "fps": inst["fps"] if inst else saved.get("fps", 15),
                "frames": inst["frames"] if inst else 0,
                "error": inst.get("error") if inst else None,
            }

        if action == "stop":
            if raw_iid:
                self._stop_instance(instance_id)
            else:
                self.stop()
            return {"state": "idle"}

        if action == "start":
            merged = self._merge_start_args(instance_id, args)
            include_gmsl = bool(merged.get("include_gmsl", False))
            device_path = str(merged.get("device_path") or merged.get("device") or "").strip()
            device_name = str(merged.get("device_name") or "").strip()
            cams = enumerate_ext_cameras(include_gmsl=include_gmsl)
            with self._lock:
                self._available_devices = cams

            if not device_path:
                if not cams:
                    return {"error": "No external USB/UVC camera detected", "state": "idle"}
                device_path = cams[0]["path"]
                device_name = device_name or cams[0]["name"]

            available_formats: list[str] = []
            for c in cams:
                if c["path"] == device_path:
                    available_formats = list(c.get("formats", ()))
                    device_name = device_name or c["name"]
                    break

            resolution = str(merged.get("resolution") or "1280x720")
            width, height = self._parse_resolution(resolution)
            fps = max(1.0, min(30.0, float(merged.get("fps") or 15.0)))
            pixel_format = str(merged.get("pixel_format") or "auto")

            self._stop_instance(instance_id)
            if self._ros2 is not None:
                from sensor_msgs.msg import CompressedImage
                node, pub = self._create_core_publisher("omni_ext_cam", instance_id, topic, CompressedImage, depth=5)
            else:
                node, pub = None, None

            inst = {
                "device_path": device_path, "device_name": device_name,
                "width": width, "height": height, "fps": fps,
                "pixel_format": pixel_format, "available_formats": available_formats,
                "topic": topic, "node": node, "pub": pub,
                "stop": threading.Event(), "ready": threading.Event(),
                "opened": False, "frames": 0, "error": None,
            }
            err = self._launch_and_wait_open(
                instance_id, inst,
                thread_name=f"ext_cam_{instance_id}",
                open_timeout=float(self._cfg.get("open_timeout_s", 3.0)),
                device_label=f"camera device {device_path}",
            )
            if err is not None:
                return {"state": "idle", "device_path": device_path, "error": err}
            return {
                "state": "running",
                "device_path": device_path,
                "device_name": device_name,
                "resolution": f"{width}x{height}",
                "pixel_format": pixel_format,
                "fps": fps,
                "topic_out": [{"topic": topic, "format": "image/jpeg"}],
            }

        return {"error": f"Unknown ext_camera action: {action!r}"}
