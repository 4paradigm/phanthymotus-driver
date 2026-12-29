#!/usr/bin/env python3
"""
drivers/unitree/go2/ext_devices.py — External mic and camera plugins (multiInstance).

Enumerates system audio/video devices, including RealSense color cameras and
excluding the built-in mic. Each external device can be started as an independent
tool instance on the canvas.
"""

import glob
import logging
import os
import re
import subprocess
import threading
import time
import uuid
from typing import Any, Optional
from pathlib import Path

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Header
from sensor_msgs.msg import CompressedImage
from audio_msgs.msg import AudioChunk

import body_mount
import camera_specs

log = logging.getLogger(__name__)

_LOW_LAT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
    durability=DurabilityPolicy.VOLATILE,
)

JPEG_QUALITY = 80
# Share a failed probe across the immediate config/start pair for one camera.
INTRINSICS_RETRY_SECONDS = 5.0

# Preferred pixel format order when auto-selecting
_FOURCC_PRIORITY = ['MJPG', 'H264', 'YUYV']


# ── Device Enumeration ────────────────────────────────────────────────────────

def _enumerate_ext_mics() -> list[dict]:
    """List external USB microphone input devices via arecord -l, fallback to sounddevice."""
    devices = []

    # Primary: parse arecord -l (works reliably in Docker with /dev/snd mapped)
    try:
        output = subprocess.check_output(['arecord', '-l'], text=True, timeout=5, stderr=subprocess.DEVNULL)
        for line in output.splitlines():
            if not line.startswith('card '):
                continue
            # Format: "card N: NAME [DESC], device M: ..."
            name_lower = line.lower()
            if 'realsense' in name_lower or 'intel' in name_lower:
                continue
            # Skip NVIDIA APE internal devices
            if 'ape' in name_lower or 'tegra' in name_lower:
                continue
            try:
                card_part = line.split(':')[0]  # "card N"
                card_num = int(card_part.split()[1])
                device_part = line.split('device')[1].split(':')[0].strip()
                device_num = int(device_part)
                # Extract description between [ ]
                desc = line.split('[')[1].split(']')[0] if '[' in line else f"card{card_num}"
                alsa_id = f"hw:{card_num},{device_num}"
                devices.append({
                    "index": card_num,
                    "device_num": device_num,
                    "alsa_id": alsa_id,
                    "name": desc,
                })
            except (IndexError, ValueError):
                continue
    except Exception as e:
        log.debug(f"[ext_mic] arecord -l failed: {e}")

    if devices:
        return devices

    # Second try: pyalsaaudio — works when PortAudio doesn't enumerate USB audio (e.g. Jetson)
    try:
        import alsaaudio
        capture_pcms = set(alsaaudio.pcms(alsaaudio.PCM_CAPTURE))
        # Parse full names from /proc/asound/cards: "N [short]: driver - Full Name"
        full_names: dict[int, str] = {}
        try:
            with open('/proc/asound/cards') as f:
                for line in f:
                    m = re.match(r'\s*(\d+)\s+\[\S+\s*\]:\s*\S+\s+-\s+(.+)', line)
                    if m:
                        full_names[int(m.group(1))] = m.group(2).strip()
        except Exception:
            pass
        for idx, card_name in enumerate(alsaaudio.cards()):
            name_lower = card_name.lower()
            if 'realsense' in name_lower or 'intel' in name_lower:
                continue
            if 'ape' in name_lower or 'tegra' in name_lower or 'hda' in name_lower:
                continue
            alsa_id = f"hw:CARD={card_name},DEV=0"
            if alsa_id not in capture_pcms:
                continue
            display_name = full_names.get(idx, card_name)
            devices.append({
                "index": idx,
                "alsa_id": alsa_id,
                "name": display_name,
            })
        if devices:
            return devices
    except Exception as e:
        log.debug(f"[ext_mic] pyalsaaudio enumeration failed: {e}")

    # Fallback: sounddevice
    try:
        import sounddevice as sd
    except ImportError:
        log.warning("[ext_mic] sounddevice not installed and arecord unavailable")
        return []

    for i, dev in enumerate(sd.query_devices()):
        if dev['max_input_channels'] < 1:
            continue
        name = dev['name'].lower()
        if 'realsense' in name or 'intel' in name:
            continue
        devices.append({
            "index": i,
            "alsa_id": i,
            "name": dev['name'],
            "channels": dev['max_input_channels'],
            "sample_rate": int(dev['default_samplerate']),
        })
    return devices


def _realsense_usb_path(device_path: str) -> str:
    """Read the selected V4L2 node's physical USB identity, not a camera index."""
    device = Path('/sys/class/video4linux') / Path(device_path).name / 'device'
    try:
        for parent in device.resolve(strict=True).parents:
            if (parent / 'idVendor').is_file():
                return str(parent)
    except OSError:
        # USB removal can race both symlink resolution and ancestor inspection.
        # A failed node must not abort discovery of other connected cameras.
        return ''
    return ''


def _usb_serial(usb_path: str) -> str:
    """Identify the current camera without opening the SDK or exposing its serial."""
    try:
        return (Path(usb_path) / 'serial').read_text().strip()
    except (OSError, UnicodeError):
        return ''


def _enumerate_ext_cameras() -> list[dict]:
    """List V4L2 cameras, including only the color interfaces of RealSense."""
    devices = []
    for path in sorted(glob.glob('/dev/video*')):
        try:
            info = subprocess.check_output(
                ['v4l2-ctl', '-d', path, '--info'],
                text=True, timeout=2, stderr=subprocess.DEVNULL,
                env={**os.environ, 'LC_ALL': 'C'},
            )
        except Exception:
            continue

        is_realsense = 'realsense' in info.lower()
        # Capabilities describes the whole device, including its sibling nodes.
        # Device Caps describes this node; metadata siblings are not cameras.
        caps = info.split('Device Caps', 1)[-1].split('Media Driver Info', 1)[0]
        if 'Video Capture' not in caps:
            continue

        name = "Unknown"
        for line in info.splitlines():
            if 'Card type' in line:
                name = line.split(':', 1)[-1].strip()
                break

        # Probe supported pixel formats and resolutions via v4l2-ctl --list-formats-ext.
        # If the probe succeeds but returns no formats, the node is not a real capture device
        # (e.g. secondary metadata interface) — skip it.
        formats: list[str] = []
        resolutions: list[str] = []
        fmt_probe_ok = False
        try:
            fmt_out = subprocess.check_output(
                ['v4l2-ctl', '-d', path, '--list-formats-ext'],
                text=True, timeout=2, stderr=subprocess.DEVNULL,
                env={**os.environ, 'LC_ALL': 'C'},
            )
            fmt_probe_ok = True
            formats = list(dict.fromkeys(f.rstrip() for f in re.findall(
                r"\[\d+\]:\s*'([^']{4})'", fmt_out)))
            for line in fmt_out.splitlines():
                m = re.search(r'Size: Discrete (\d+x\d+)', line)
                if m and m.group(1) not in resolutions:
                    resolutions.append(m.group(1))
        except Exception:
            pass

        # Probe succeeded but no formats → secondary/metadata node, not usable for capture
        if fmt_probe_ok and not formats:
            continue

        # The RealSense stereo module exposes depth/IR formats (including UYVY
        # on IR nodes). Accept verified color formats, never an unprobed node.
        if is_realsense:
            if not set(formats).intersection({'YUYV', 'MJPG', 'RGB3', 'BGR3'}):
                continue
            if set(formats).intersection({'Z16', 'GREY', 'Y8I', 'Y12I', 'Y16'}):
                continue
            name += ' (RealSense)'

        usb_path = _realsense_usb_path(path) if is_realsense else ''
        if is_realsense and not usb_path:
            continue
        devices.append({"path": path, "name": name, "formats": formats, "resolutions": resolutions,
                        "realsense": is_realsense,
                        "usb_path": usb_path})
    return devices


# ── ROS2 Nodes ────────────────────────────────────────────────────────────────

class _ExtMicNode(Node):
    """Captures audio from a system input device and publishes AudioChunk."""

    def __init__(self, device_index, device_name: str, namespace: str, instance_id: str):
        node_name = f"ext_mic_{instance_id.replace('-', '_')}"
        super().__init__(node_name)
        self._device_index = device_index  # alsa_id string (hw:CARD=...) or numeric index
        self._device_name = device_name
        self._instance_id = instance_id
        self._topic = f"/{namespace}/ext_mic/{instance_id.replace('-', '_')}/audio"
        self._pub = self.create_publisher(AudioChunk, self._topic, _LOW_LAT_QOS)
        self._stream = None
        self._alsa_pcm = None   # used when device_index is an ALSA card name string
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._alsa_native_rate: int = 16000
        self._alsa_rate_locked: bool = False
        self._alsa_probe_samples: int = 0
        self._alsa_probe_start: float = 0.0
        self.state = "idle"

    def _is_alsa_id(self) -> bool:
        return isinstance(self._device_index, str) and self._device_index.startswith("hw:CARD=")

    def start(self) -> dict:
        if self.state == "running":
            return self._status_dict()
        if self._is_alsa_id():
            self._start_alsaaudio()
        else:
            self._start_sounddevice()
        self.state = "running"
        log.info(f"[ext_mic] started device={self._device_name} ({self._device_index}) → {self._topic}")
        return self._status_dict()

    def _start_sounddevice(self):
        import sounddevice as sd
        self._stream = sd.InputStream(
            device=self._device_index,
            samplerate=16000, channels=1, dtype='int16',
            blocksize=512, callback=self._audio_cb,
        )
        self._stream.start()

    def _start_alsaaudio(self):
        import alsaaudio
        # alsa_id format: "hw:CARD=Pro,DEV=0"
        card_part = self._device_index.split("hw:CARD=", 1)[1].split(",DEV=")[0]
        card_idx = alsaaudio.cards().index(card_part)
        self._alsa_pcm = alsaaudio.PCM(
            type=alsaaudio.PCM_CAPTURE,
            mode=alsaaudio.PCM_NORMAL,
            rate=16000, channels=1,
            format=alsaaudio.PCM_FORMAT_S16_LE,
            periodsize=512,
            cardindex=card_idx,
        )
        # Init dynamic rate probe fields (timer starts on first real read in loop)
        self._alsa_native_rate = 16000
        self._alsa_rate_locked = False
        self._alsa_probe_samples = 0
        self._alsa_probe_start = 0.0
        self._running = True
        self._thread = threading.Thread(target=self._alsa_capture_loop, daemon=True)
        self._thread.start()

    def _alsa_capture_loop(self):
        first_read = True
        _pub_buf = bytearray()       # accumulate resampled bytes until we have a full 512-sample chunk
        _TARGET = 1024               # 512 int16 samples @ 16 kHz = 1024 bytes
        while self._running:
            length, data = self._alsa_pcm.read()
            if length <= 0:
                continue

            # Start probe timer on first actual data (not before thread start,
            # to avoid counting ALSA init latency as part of elapsed time)
            if first_read:
                self._alsa_probe_start = time.monotonic()
                self._alsa_probe_samples = 0
                first_read = False

            # Phase 1: accumulate samples to measure actual hardware rate
            if not self._alsa_rate_locked:
                self._alsa_probe_samples += length
                elapsed = time.monotonic() - self._alsa_probe_start
                if elapsed >= 0.5:
                    measured = int(self._alsa_probe_samples / elapsed)
                    std_rates = [8000, 11025, 16000, 22050, 32000, 44100, 48000]
                    self._alsa_native_rate = min(std_rates, key=lambda r: abs(r - measured))
                    self._alsa_rate_locked = True
                    print(f"[ext_mic] detected native_rate={self._alsa_native_rate} (measured={measured})", flush=True)
                    log.info(f"[ext_mic] detected native_rate={self._alsa_native_rate} (measured={measured})")
                continue  # discard probe data, don't publish

            # Phase 2: resample to 16000 Hz if device delivers a different rate
            if self._alsa_native_rate != 16000:
                samples = np.frombuffer(data, dtype=np.int16).astype(np.float32)
                n_out = int(len(samples) * 16000 / self._alsa_native_rate)
                if n_out <= 0:
                    continue
                x_new = np.linspace(0, len(samples) - 1, n_out)
                data = np.interp(x_new, np.arange(len(samples)), samples).astype(np.int16).tobytes()
                # After downsampling the chunk may be too small for the VAD (< 512 samples).
                # Buffer until we have a full TARGET-byte chunk before publishing.
                _pub_buf += data
                while len(_pub_buf) >= _TARGET:
                    chunk = bytes(_pub_buf[:_TARGET])
                    _pub_buf = _pub_buf[_TARGET:]
                    msg = AudioChunk()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.format = "audio/pcm-16k"
                    msg.data = list(chunk)
                    self._pub.publish(msg)
                continue

            msg = AudioChunk()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format = "audio/pcm-16k"
            msg.data = list(data)
            self._pub.publish(msg)

    def stop(self) -> dict:
        self._running = False
        if self._thread:
            self._thread.join(timeout=3)
            self._thread = None
        if self._alsa_pcm:
            self._alsa_pcm.close()
            self._alsa_pcm = None
        if self._stream:
            self._stream.stop()
            self._stream.close()
            self._stream = None
        self.state = "idle"
        return self._status_dict()

    def _audio_cb(self, indata, frames, time_info, status):
        if status:
            log.debug(f"[ext_mic] sounddevice status: {status}")
        msg = AudioChunk()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.format = "audio/pcm-16k"
        msg.data = list(indata.tobytes())
        self._pub.publish(msg)

    def _status_dict(self) -> dict:
        return {
            "state": self.state,
            "device_name": self._device_name,
            "device_index": self._device_index,
            "topic_in": [],
            "topic_out": [{"topic": self._topic, "format": "audio/pcm-16k", "desc": ""}],
        }


class _ExtCameraNode:
    """Manages a subprocess that captures video from a V4L2 device and publishes JPEG."""

    def __init__(self, device_path: str, device_name: str, namespace: str, instance_id: str,
                 fps: int = 15, width: int = 1920, height: int = 1080,
                 pixel_format: str = "auto", available_formats: Optional[list] = None):
        self._device_path = device_path
        self._device_name = device_name
        self._instance_id = instance_id
        self._namespace = namespace
        self._topic = f"/{namespace}/ext_camera/{instance_id.replace('-', '_')}/rgb"
        self._fps = fps
        self._width = width
        self._height = height
        self._pixel_format = pixel_format
        self._available_formats: list = available_formats or []
        self._proc: Optional[Any] = None
        self.state = "idle"

    def start(self) -> dict:
        if self.state == "running" and self._proc is not None and self._proc.is_alive():
            return self._status_dict()
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        self._proc = ctx.Process(
            target=_run_ext_camera_process,
            args=(self._device_path, self._namespace, self._instance_id,
                  self._fps, self._width, self._height,
                  self._pixel_format, self._available_formats),
            name=f"ext_camera_{self._instance_id}",
            daemon=True,
        )
        self._proc.start()
        self.state = "running"
        print(f"[ext_camera] subprocess started → pid={self._proc.pid} device={self._device_path} "
              f"({self._width}x{self._height}@{self._fps}) → {self._topic}", flush=True)
        return self._status_dict()

    def stop(self) -> dict:
        if self._proc is not None and self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(timeout=3.0)
            if self._proc.is_alive():
                self._proc.kill()
                self._proc.join(timeout=2.0)
        self._proc = None
        self.state = "idle"
        return self._status_dict()

    def _status_dict(self) -> dict:
        state = self.state
        if state == "running" and (self._proc is None or not self._proc.is_alive()):
            state = "error"
        return {
            "state": state,
            "channel": "rgb",
            "device_path": self._device_path,
            "device_name": self._device_name,
            "topic_in": [],
            "topic_out": [{"topic": self._topic, "format": "image/jpeg", "desc": ""}],
        }


def _run_ext_camera_process(device_path: str, namespace: str, instance_id: str,
                            fps: int, width: int, height: int,
                            pixel_format: str, available_formats: list) -> None:
    """Ext camera subprocess entry — independent GIL for full throughput."""
    from common import logsafe
    logsafe.install(check_fd=False)
    import cv2
    import rclpy
    from rclpy.node import Node as _Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from sensor_msgs.msg import CompressedImage as _CompressedImage

    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
    )

    _FOURCC_PRIO = ['MJPG', 'H264', 'YUYV']
    _JPEG_Q = 80

    rclpy.init()
    node_name = f"ext_camera_{instance_id.replace('-', '_')}"
    node = _Node(node_name)
    topic = f"/{namespace}/ext_camera/{instance_id.replace('-', '_')}/rgb"
    pub = node.create_publisher(_CompressedImage, topic, _QOS)

    cap = cv2.VideoCapture(device_path)
    if not cap.isOpened():
        node.get_logger().error(f"[ext_camera] Cannot open device: {device_path}")
        node.destroy_node()
        rclpy.shutdown()
        return

    # Set FOURCC
    fourcc = None
    if pixel_format == "auto":
        for f in _FOURCC_PRIO:
            if f in available_formats:
                fourcc = cv2.VideoWriter_fourcc(*f)
                break
    else:
        try:
            fourcc = cv2.VideoWriter_fourcc(*pixel_format)
        except Exception:
            pass
    if fourcc is not None:
        cap.set(cv2.CAP_PROP_FOURCC, fourcc)

    actual = int(cap.get(cv2.CAP_PROP_FOURCC))
    actual_str = "".join([chr((actual >> 8 * i) & 0xFF) for i in range(4)])
    mjpg_passthrough = (actual_str == "MJPG")
    if mjpg_passthrough:
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    node.get_logger().info(
        f"[ext_camera] capture started — {device_path} {width}x{height}@{fps} "
        f"fourcc={actual_str} passthrough={mjpg_passthrough}"
    )

    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                import time
                time.sleep(0.1)
                continue
            if mjpg_passthrough:
                jpeg_bytes = frame.tobytes()
            else:
                _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, _JPEG_Q])
                jpeg_bytes = jpeg.tobytes()
            msg = _CompressedImage()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.format = "jpeg"
            msg.data = jpeg_bytes
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        rclpy.shutdown()


# ── Plugins ───────────────────────────────────────────────────────────────────

TOOLS_EXT_MIC = [
    {
        "name": "ext_mic",
        "type": "sensor",
        "multiInstance": True,
        "description": "External USB microphone — captures audio and publishes PCM-16k",
        "inputSchema": {
            "type": "object",
            "properties": {
                "action": {
                    "type": "string",
                    "enum": ["start", "stop", "info"],
                    "description": "Action to perform",
                },
            },
            "required": ["action"],
        },
        "configSchema": {
            "type": "object",
            "properties": {
                "device_index": {
                    "type": "string",
                    "description": "音频设备",
                    "scope": "instance",
                },
                "device_name":  {"type": "string", "description": "设备名称", "scope": "instance"},
            },
        },
        "topic_in": [],
        "topic_out": [{"format": "audio/pcm-16k", "desc": "external mic audio"}],
    }
]

TOOLS_EXT_CAMERA = [
    {
        "name": "ext_camera",
        "type": "sensor",
        "multiInstance": True,
        "description": "External camera (action cam / USB cam) — captures JPEG video",
        "inputSchema": {"type": "object", "properties": {}},
        "configSchema": {
            "type": "object",
            "properties": {
                "device_path": {"type": "string", "description": "设备路径 (如 /dev/video2)", "scope": "instance"},
                "device_name": {"type": "string", "description": "设备名称", "scope": "instance"},
                "fps":         {"type": "integer", "description": "帧率", "default": 15, "scope": "instance"},
                "resolution":  {"type": "string", "description": "分辨率 (如 1920x1080)", "default": "1920x1080", "scope": "instance"},
            },
        },
        "topic_in": [],
        "topic_out": [{"format": "image/jpeg", "desc": "external camera JPEG stream"}],
    }
]


class ExtMicPlugin:
    PREFIX = "ext_mic"

    def __init__(self, plugin_cfg: dict, namespace: str, executor):
        self._namespace = namespace
        self._executor = executor
        self._nodes: dict[str, _ExtMicNode] = {}
        self._available_devices = _enumerate_ext_mics()
        log.info(f"[ext_mic] found {len(self._available_devices)} external mic device(s)")
        for d in self._available_devices:
            log.info(f"  [{d['index']}] {d['name']}")

    def get_tools(self) -> list:
        # Build dynamic configSchema with enumerated devices
        device_options = [{"const": d.get("alsa_id", str(d["index"])), "title": d["name"]} for d in self._available_devices]
        tool = dict(TOOLS_EXT_MIC[0])
        tool["configSchema"] = {
            "type": "object",
            "properties": {
                "device_index": {
                    "type": "string",
                    "description": "音频设备",
                    "scope": "instance",
                    "oneOf": device_options if device_options else [{"const": "", "title": "无可用设备"}],
                },
                "device_name": {"type": "string", "description": "设备名称", "scope": "instance"},
            },
        }
        return [tool]

    def start(self) -> None:
        pass  # Don't auto-start — wait for canvas to start instances

    def stop(self) -> None:
        for key in list(self._nodes.keys()):
            self._nodes[key].stop()
            self._executor.remove_node(self._nodes[key])
            del self._nodes[key]

    def dispatch(self, action: str, args: dict) -> dict | None:
        instance_id = args.get("instance_id", "")

        if action == "info":
            if instance_id and instance_id in self._nodes:
                return self._nodes[instance_id]._status_dict()
            # Infer topic from namespace + instance_id even before start
            inferred_topic = f"/{self._namespace}/ext_mic/{instance_id.replace('-', '_')}/audio" if instance_id else ""
            return {
                "state": "idle",
                "available_devices": self._available_devices,
                "active_instances": list(self._nodes.keys()),
                "topic_in": [],
                "topic_out": [{"topic": inferred_topic, "format": "audio/pcm-16k", "desc": "external mic audio"}],
            }

        elif action == "start":
            if not instance_id:
                raise ValueError("instance_id is required for multiInstance tool")
            device_id = args.get("device_index")  # alsa_id string like "hw:0,0" or integer index
            device_name = args.get("device_name", "")
            if not device_id:
                # Try to pick first available device
                if self._available_devices:
                    device_id = self._available_devices[0].get("alsa_id", self._available_devices[0]["index"])
                    device_name = self._available_devices[0]["name"]
                else:
                    raise ValueError("No external mic device available")
            # Try to convert to int for sounddevice numeric index, keep string for alsa_id
            try:
                device_id = int(device_id)
            except (ValueError, TypeError):
                pass  # keep as string (alsa_id like "hw:0,0")
            if instance_id not in self._nodes:
                node = _ExtMicNode(device_id, device_name, self._namespace, instance_id)
                self._executor.add_node(node)
                self._nodes[instance_id] = node
            return self._nodes[instance_id].start()

        elif action == "stop":
            if instance_id and instance_id in self._nodes:
                result = self._nodes[instance_id].stop()
                self._executor.remove_node(self._nodes[instance_id])
                del self._nodes[instance_id]
                return result
            elif not instance_id:
                # Stop all
                for key in list(self._nodes.keys()):
                    self._nodes[key].stop()
                    self._executor.remove_node(self._nodes[key])
                    del self._nodes[key]
                return {"state": "idle"}
            return {"state": "idle"}

        return None


class _StereoCameraNode:
    def __init__(self, session, instance_id, channel):
        self.session, self.instance_id, self.channel = session, instance_id, channel

    def start(self):
        return self.session.start(self.instance_id, self.channel)

    def stop(self):
        self.session.stop(self.instance_id)
        return self._status_dict()

    def _status_dict(self):
        return self.session.info(self.instance_id, self.channel)


class ExtCameraPlugin:
    PREFIX = "ext_camera"

    def __init__(self, plugin_cfg: dict, namespace: str, executor, network_iface: str = ''):
        self._namespace = namespace
        self._executor = executor
        self._network_iface = network_iface
        self._lock = threading.RLock()
        self._nodes = {}
        self._instance_configs = {}
        self._sessions = {}
        self._intrinsics = {}  # (usb_path, serial) -> (factory dict or error, retry deadline)
        self._probing = {}     # (usb_path, serial) -> Event signaled when the probe finishes
        self._seen_realsense = set()
        self._available_devices = _enumerate_ext_cameras()
        # A measured RealSense mount enables the dynamic depth body_mount;
        # a malformed one is reported and treated as not measured.
        self._mount = self._mount_error = self._mount_epoch = None
        try:
            self._mount = body_mount.parse_config((plugin_cfg or {}).get('realsense_mount'))
        except ValueError as exc:
            self._mount_error = str(exc)
            log.warning(f'[ext_camera] {exc}; depth body_mount disabled')
        self._remember_realsense(self._available_devices)
        if self._mount:
            log.warning('[ext_camera] Experimental body_mount: IMU tilt signs were checked on a real Go2 '
                        'on 2026-12-21 and 2026-12-25. Extrinsic accuracy is not validated. '
                        'Verify floor projection on this robot before navigating.')
            self._mount_epoch = f'go2-ext-camera-{uuid.uuid4().hex[:12]}'

    def _remember_realsense(self, devices):
        # One measured mount cannot describe several cameras. Remember every camera
        # seen so a later V4L2 scan that misses one cannot re-enable the mount.
        identities = {
            serial or device['usb_path']
            for device in devices
            if device.get('realsense') and device.get('usb_path')
            for serial in [_usb_serial(device['usb_path'])]
        }
        self._seen_realsense.update(identities)
        if self._mount and len(self._seen_realsense) > 1:
            self._mount = self._mount_epoch = None
            self._mount_error = (
                'realsense_mount describes one camera, but several RealSense cameras were seen. '
                'The mount is disabled; keep only the measured camera and restart the driver.'
            )
            log.warning('[ext_camera] %s', self._mount_error)
            return list(self._sessions.values())
        return []

    def get_tools(self) -> list:
        devices = [{"const": d["path"], "title": f"{d['name']} ({d['path']})"}
                   for d in self._available_devices]
        resolutions = list(dict.fromkeys(r for d in self._available_devices
                                         for r in d.get('resolutions', []))) or ['1280x720']
        formats = ['auto'] + list(dict.fromkeys(f for d in self._available_devices
                                               for f in d.get('formats', [])))
        tool = dict(TOOLS_EXT_CAMERA[0])
        tool['description'] = ('External camera — channel selects RGB, RealSense depth, or left infrared. '
                               'Infrared is light intensity, not temperature.')
        tool['configSchema'] = {'type': 'object', 'properties': {
            'device_path': {'type': 'string', 'description': '摄像头设备', 'scope': 'instance',
                            'oneOf': devices or [{'const': '', 'title': '无可用设备'}]},
            'channel': {'type': 'string', 'title': 'channel', 'scope': 'instance',
                        'enum': ['rgb', 'depth', 'infrared'], 'default': 'rgb',
                        'description': 'rgb 彩色；depth 深度；infrared 左近红外（非热成像）'},
            'fps': {'type': 'integer', 'scope': 'instance', 'default': 15, 'minimum': 1,
                    'maximum': 60, 'description': 'RGB 帧率；深度/红外按 USB 连接自动选择 6 或 15fps'},
            'resolution': {'type': 'string', 'scope': 'instance', 'enum': resolutions,
                           'default': '1280x720' if '1280x720' in resolutions else resolutions[0],
                           'description': 'RGB 分辨率；深度/红外固定 640x480'},
            'pixel_format': {'type': 'string', 'scope': 'instance', 'enum': formats,
                             'default': 'auto', 'description': 'RGB 像素格式；深度 Z16 / 红外 Y8 自动选择'},
        }}
        return [tool]

    def start(self):
        pass

    def stop(self):
        with self._lock:
            for node in self._nodes.values():
                node.stop()
            self._nodes.clear()

    def _topic(self, instance_id, channel):
        topic = f"/{self._namespace}/ext_camera/{instance_id.replace('-', '_')}/{channel}" if instance_id else ''
        return [{'topic': topic, 'format': 'image/depth-zlib' if channel == 'depth' else 'image/jpeg'}]

    def _camera_info(self, cfg, topic_out):
        """Declaration of the current output, answered whether or not it streams."""
        topic = topic_out[0]['topic']
        if not topic or not cfg:
            # Never configured: no camera was selected, so there is nothing to declare.
            return [], None
        channel = cfg.get('channel', 'rgb')
        # Another instance's V4L2 scan can temporarily miss this node.
        usb_path = cfg.get('realsense_usb_path')
        realsense = bool(usb_path)
        if channel == 'rgb':
            width, height = cfg.get('width'), cfg.get('height')
        else:
            from realsense import WIDTH as width, HEIGHT as height
        factory = None
        if realsense:
            serial = _usb_serial(usb_path)
            key = (usb_path, serial)
            if not serial:
                factory = 'RealSense USB serial unavailable'
            elif key in self._probing:
                factory = 'RealSense intrinsics probe in progress; query info again'
            elif key not in self._intrinsics:
                factory = 'No intrinsics cached for this camera; re-run config/start'
            else:
                factory, _ = self._intrinsics[key]
        error = factory if isinstance(factory, str) else None
        if isinstance(factory, dict):
            factory = factory['rgb'].get(f'{width}x{height}') if channel == 'rgb' else factory.get(channel)
        else:
            factory = None
        try:
            return [camera_specs.declaration(topic=topic, format=topic_out[0]['format'],
                                             channel=channel, namespace=self._namespace,
                                             width=width, height=height, realsense=realsense,
                                             factory=factory, mount_epoch=self._mount_epoch)], error
        except ValueError as exc:
            return [], str(exc)

    _PROBE_WAIT_S = 6.0  # slightly above realsense.read_intrinsics's ~5.5 s cap

    def _wait_for_probe(self, instance_id):
        """Wait (outside the lock) if this instance's RealSense probe is in flight."""
        with self._lock:
            usb_path = self._instance_configs.get(instance_id, {}).get('realsense_usb_path')
        if not usb_path:
            return
        serial = _usb_serial(usb_path)
        if not serial:
            return
        with self._lock:
            waiter = self._probing.get((usb_path, serial))
        if waiter is not None:
            waiter.wait(timeout=self._PROBE_WAIT_S)

    def _read_intrinsics(self, instance_id, args, devices):
        """Probe the selected RealSense before `dispatch` takes the lock.

        A probe can take seconds; holding the lock for it would stall `info`
        for every other instance.
        Agent Core reads `camera_info` from `info` once just before starting
        consumers, so returning early would start navi without intrinsics.
        If another instance on the same RealSense is already probing, wait
        boundedly on its completion event so the second card does not report
        `K: null` while the first probe is still running.
        """
        waiter = None
        done = None
        with self._lock:
            path = args.get('device_path') or self._instance_configs.get(instance_id, {}).get('device_path')
            self._available_devices = devices
            device = next((d for d in devices if d['path'] == path), None) if path else (
                devices[0] if devices else None)
            usb_path = (device or {}).get('usb_path')
            if not device or not device.get('realsense') or not usb_path:
                return
            serial = _usb_serial(usb_path)
            key = (usb_path, serial)
            if not serial:
                return
            if key in self._probing:
                waiter = self._probing[key]
            else:
                if key in self._intrinsics:
                    _, retry_at = self._intrinsics[key]
                    if retry_at is None or time.monotonic() < retry_at:
                        return
                done = threading.Event()
                self._probing[key] = done
        if waiter is not None:
            waiter.wait(timeout=self._PROBE_WAIT_S)
            return
        try:
            try:
                from realsense import read_intrinsics
                result = read_intrinsics(usb_path)
            except Exception as exc:  # Declared as unknown; never blocks streaming.
                result = f'RealSense intrinsics unavailable: {exc}'
                log.warning(f'[ext_camera] {result}')
            with self._lock:
                # Unplug/replug can race the out-of-process probe.
                if _usb_serial(usb_path) == serial:
                    retry_at = time.monotonic() + INTRINSICS_RETRY_SECONDS if isinstance(result, str) else None
                    self._intrinsics[key] = (result, retry_at)
        finally:
            with self._lock:
                self._probing.pop(key, None)
            done.set()

    def _info(self, instance_id):
        cfg = self._instance_configs.get(instance_id, {})
        channel = cfg.get('channel', 'rgb')
        info = (self._nodes[instance_id]._status_dict() if instance_id in self._nodes else {'state': 'idle'})
        topic_out = self._topic(instance_id, channel)
        camera_info, error = self._camera_info(cfg, topic_out)
        result = {**info, 'channel': channel, 'device_path': cfg.get('device_path', ''),
                  'topic_in': [], 'topic_out': topic_out, 'camera_info': camera_info,
                  'available_devices': self._available_devices,
                  'active_instances': list(self._nodes)}
        if error:
            result['camera_info_error'] = error
        if channel == 'depth':
            result['realsense_mount'] = {'configured': self._mount is not None,
                                         'measured_on': (self._mount or {}).get('measured_on'),
                                         'error': self._mount_error}
        return result

    def _validate(self, cfg, devices):
        cfg = dict(cfg)
        channel = cfg.setdefault('channel', 'rgb')
        if channel not in ('rgb', 'depth', 'infrared'):
            raise ValueError('channel must be rgb, depth or infrared')
        path = cfg.get('device_path') or (devices[0]['path'] if devices else '')
        device = next((d for d in devices if d['path'] == path), None)
        if device is None:
            raise ValueError('Selected external camera is unavailable')
        cfg['device_path'] = path
        cfg['realsense_usb_path'] = device.get('usb_path') if device.get('realsense') else None
        if channel != 'rgb':
            if not device.get('realsense') or not device.get('usb_path'):
                raise ValueError('depth/infrared requires a RealSense camera with a resolvable physical USB path')
        else:
            fps = cfg.setdefault('fps', 15)
            if isinstance(fps, bool) or not isinstance(fps, int) or not 1 <= fps <= 60:
                raise ValueError('RGB fps must be an integer between 1 and 60')
            available_resolutions = device.get('resolutions', [])
            default_resolution = ('1280x720' if '1280x720' in available_resolutions
                                  else (available_resolutions[0] if available_resolutions else '1280x720'))
            resolution = cfg.setdefault('resolution', default_resolution)
            if not isinstance(resolution, str) or not re.fullmatch(r'[1-9][0-9]{1,4}x[1-9][0-9]{1,4}', resolution):
                raise ValueError('RGB resolution must be WIDTHxHEIGHT')
            if device.get('resolutions') and resolution not in device['resolutions']:
                raise ValueError('RGB resolution is not advertised by the selected camera')
            cfg['width'], cfg['height'] = map(int, resolution.split('x'))
            fmt = cfg.setdefault('pixel_format', 'auto')
            if fmt != 'auto' and fmt not in device.get('formats', []):
                raise ValueError('RGB pixel_format is not advertised by the selected camera')
        return cfg, device

    def _make_node(self, instance_id, cfg, device):
        channel = cfg['channel']
        if channel == 'rgb':
            for other, node in self._nodes.items():
                other_cfg = self._instance_configs[other]
                if other != instance_id and other_cfg['channel'] == 'rgb' and other_cfg['device_path'] == cfg['device_path']:
                    raise ValueError('RGB device is already in use by another instance')
            return _ExtCameraNode(device['path'], device['name'], self._namespace, instance_id,
                                  fps=cfg['fps'], width=cfg['width'], height=cfg['height'],
                                  pixel_format=cfg['pixel_format'], available_formats=device['formats'])
        from realsense import RealSenseSession
        usb_path = device['usb_path']
        if usb_path not in self._sessions:
            mount = ({'matrix': body_mount.body_from_optical(self._mount), 'epoch': self._mount_epoch}
                     if self._mount else None)
            self._sessions[usb_path] = RealSenseSession(self._namespace, usb_path, mount=mount,
                                                        network_iface=self._network_iface)
        return _StereoCameraNode(self._sessions[usb_path], instance_id, channel)

    def dispatch(self, action, args):
        instance_id = args.get('instance_id', '')
        if action in ('config', 'start'):
            if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]{0,127}', instance_id):
                raise ValueError('A valid instance_id is required')
            # One V4L2 snapshot for the probe and validation, outside the plugin lock.
            devices = _enumerate_ext_cameras()
            self._read_intrinsics(instance_id, args, devices)
            with self._lock:
                sessions_to_drop = self._remember_realsense(devices)
            for session in sessions_to_drop:
                session.drop_mount()
        if action == 'info' and instance_id:
            self._wait_for_probe(instance_id)
        with self._lock:
            if action == 'info':
                return self._info(instance_id)
            if action == 'stop':
                if instance_id:
                    node = self._nodes.pop(instance_id, None)
                    if node is not None:
                        node.stop()
                else:
                    self.stop()
                return self._info(instance_id)
            if action not in ('config', 'start'):
                return None
            if any(key != instance_id and key.replace('-', '_') == instance_id.replace('-', '_')
                   for key in self._instance_configs):
                raise ValueError('instance_id collides with an existing ROS topic')
            supplied = {k: v for k, v in args.items() if k in
                        ('channel', 'device_path', 'device_name', 'fps', 'resolution', 'pixel_format')}
            previous = self._instance_configs.get(instance_id, {})
            cfg, device = self._validate({**previous, **supplied}, devices)
            changed = cfg != previous
            node = self._nodes.get(instance_id)
            if node is not None and changed:
                # Validate the replacement before releasing the working channel.
                replacement = self._make_node(instance_id, cfg, device)
                node.stop()
                self._nodes[instance_id] = replacement
                self._instance_configs[instance_id] = cfg
                replacement.start()
            else:
                self._instance_configs[instance_id] = cfg
                if action == 'start':
                    if node is None:
                        node = self._make_node(instance_id, cfg, device)
                        self._nodes[instance_id] = node
                    node.start()
            result = self._info(instance_id)
            if action == 'start' and result['state'] in ('starting', 'running'):
                # Lifecycle activation is separate from the first captured frame.
                # Preserve readiness/freshness; do not hide an actual start error.
                result['readiness'] = result['state']
                result['state'] = 'running'
            return result
