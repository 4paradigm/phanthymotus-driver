"""ALSA speaker playback plugin (`audio/pcm-16k` input) for X-humanoid Omni."""
from __future__ import annotations

import queue
import subprocess
import threading
from typing import Any


def discover_playback_device() -> str | None:
    """Return first usable external/USB ALSA playback device, or None."""
    try:
        out = subprocess.check_output(
            ["aplay", "-l"], text=True, timeout=4, stderr=subprocess.DEVNULL
        )
    except Exception:
        return None

    fallback = None
    for line in out.splitlines():
        if not line.startswith("card "):
            continue
        low = line.lower()
        try:
            card_num = int(line.split(":")[0].split()[1])
            dev_num = int(line.split("device")[1].split(":")[0].strip())
        except (IndexError, ValueError):
            continue
        alsa_id = f"plughw:{card_num},{dev_num}"
        if "ape" in low or "tegra" in low or "hda" in low:
            continue
        if "usb" in low or "audio" in low:
            return alsa_id
        if fallback is None:
            fallback = alsa_id
    return fallback


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._alsa_device = str(self._cfg.get("alsa_device", "")).strip()
        self._sample_rate = int(self._cfg.get("sample_rate", 16000))
        self._channels = int(self._cfg.get("channels", 1))

        self._lock = threading.RLock()
        self._state = "idle"
        self._input_topic: str | None = None
        self._node = None
        self._sub = None
        self._queue: queue.Queue[bytes | None] = queue.Queue(maxsize=64)
        self._proc: subprocess.Popen | None = None
        self._worker: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._last_error: str | None = None
        self._chunks_played = 0

    def get_tool(self) -> dict:
        return {
            "name": "speaker",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Omni ALSA 扬声器播放卡片（接收 audio/pcm-16k 音频流，可外接 USB 音箱/耳机对接 Perception TTS）"
            ),
            "topic_in": [{"format": "audio/pcm-16k"}],
            "configSchema": {
                "type": "object",
                "properties": {
                    "alsa_device": {
                        "type": "string",
                        "default": self._alsa_device,
                        "description": "ALSA 播放设备（如 plughw:0,0；留空自动探测 USB 声卡）",
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "clear", "info"],
                        "description": "Action to perform",
                    },
                    "input_topic": {"type": "string", "description": "Incoming audio/pcm-16k topic"},
                },
                "required": ["action"],
                "x-resource": "mouth",
                "x-hooks": {
                    "on_interrupt_speak": {"action": "clear"},
                    "on_interrupt_all":   {"action": "clear"},
                },
                "x-action-params": {
                    "start": {"params": ["input_topic"], "description": "Start subscribing and playing audio"},
                    "stop":  {"params": [], "description": "Stop playback and unsubscribe"},
                    "clear": {"params": [], "description": "Immediately interrupt current audio playback"},
                    "info":  {"params": [], "description": "Inspect playback state and device"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._stop_session()

    def _clear_queue_and_proc(self) -> None:
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                break
        proc = self._proc
        self._proc = None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.close()
            except Exception:
                pass
            try:
                proc.terminate()
                proc.wait(timeout=0.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _resolve_device(self) -> str | None:
        if self._alsa_device:
            return self._alsa_device
        return discover_playback_device()

    def _ensure_aplay(self, device: str) -> subprocess.Popen | None:
        if self._proc is not None and self._proc.poll() is None:
            return self._proc
        try:
            self._proc = subprocess.Popen(
                [
                    "aplay", "-q", "-D", device,
                    "-f", "S16_LE",
                    "-r", str(self._sample_rate),
                    "-c", str(self._channels),
                    "-t", "raw",
                ],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return self._proc
        except Exception as exc:
            self._last_error = f"aplay start failed on {device}: {exc}"
            self._proc = None
            return None

    def _worker_loop(self, device: str) -> None:
        while not self._stop_event.is_set():
            try:
                chunk = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            if chunk is None:
                break
            proc = self._ensure_aplay(device)
            if proc is None or proc.stdin is None:
                continue
            try:
                proc.stdin.write(chunk)
                proc.stdin.flush()
                self._chunks_played += 1
            except Exception as exc:
                self._last_error = f"aplay write failed: {exc}"
                self._clear_queue_and_proc()

    def _on_audio(self, msg: Any) -> None:
        raw = bytes(msg.data)
        if not raw:
            return
        try:
            self._queue.put_nowait(raw)
        except queue.Full:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._queue.put_nowait(raw)
            except queue.Full:
                pass

    def _start_session(self, input_topic: str | None) -> dict:
        if not input_topic:
            return {"state": "ready", "note": "No input_topic bound yet"}

        device = self._resolve_device()
        if not device:
            self._last_error = "No ALSA playback device detected"
            return {"error": self._last_error, "state": "idle"}

        self._stop_session()
        with self._lock:
            self._input_topic = input_topic
            self._last_error = None
            self._state = "ready"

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
            self._node = Node("omni_speaker_sub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
            self._sub = self._node.create_subscription(AudioChunk, input_topic, self._on_audio, qos)

        self._stop_event.clear()
        self._worker = threading.Thread(
            target=self._worker_loop, args=(device,), daemon=True, name="omni_speaker_worker"
        )
        self._worker.start()
        return {"state": "ready", "input_topic": input_topic, "alsa_device": device}

    def _stop_session(self) -> None:
        self._stop_event.set()
        self._clear_queue_and_proc()
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        if self._worker is not None:
            self._worker.join(timeout=1.0)
            self._worker = None
        if self._node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._sub = None
        with self._lock:
            self._state = "idle"

    def clear_playback(self) -> dict:
        """Explicit interface for clearing playback buffer (used by SmartMotionPlugin)."""
        self._clear_queue_and_proc()
        return {"cleared": True, "state": self._state}

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            if "alsa_device" in args and args["alsa_device"] is not None:
                self._alsa_device = str(args["alsa_device"]).strip()
            topic = args.get("input_topic") or (args.get("input_topics") or [None])[0] or self._input_topic
            return self._start_session(topic)
        if action == "stop":
            self._stop_session()
            return {"state": "idle"}
        if action == "clear":
            return self.clear_playback()
        if action == "info":
            with self._lock:
                return {
                    "state": self._state,
                    "input_topic": self._input_topic,
                    "topic_in": [{"format": "audio/pcm-16k"}],
                    "alsa_device": self._resolve_device(),
                    "chunks_played": self._chunks_played,
                    "last_error": self._last_error,
                }
        return None
