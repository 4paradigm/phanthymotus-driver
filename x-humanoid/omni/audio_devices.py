"""Zero-config ALSA speaker playback plugin (`audio/pcm-16k` input) for X-humanoid Omni.

Automatically discovers the best available playback device (preferring real
external USB speakers/headsets over Omni's onboard Microchip USB2 Controller Hub
digital audio stub, Tegra HDA HDMI, and Tegra APE virtual PCMs), and dynamically
re-probes across idle gaps so hot-plugged USB speakers work without manual config.
"""
from __future__ import annotations

import queue
import re
import subprocess
import threading
import time
from typing import Any, Callable


_HUB_MARKERS = ("controller hub", "usb2 controller hub", "0424:724a")
# Skip Jetson internal APE/Tegra/HDA and HDMI/DP audio sinks (including monitors reporting NVIDIA HDA)
_INTERNAL_SKIP_MARKERS = ("ape", "tegra", "hda", "hdmi", "nvidia")


def _is_hub_audio_line(low: str) -> bool:
    return any(m in low for m in _HUB_MARKERS)


def _is_internal_skip_line(low: str) -> bool:
    return any(m in low for m in _INTERNAL_SKIP_MARKERS)


def _parse_aplay_cards(aplay_l_output: str) -> list[dict[str, Any]]:
    """Parse `aplay -l` output into card entries."""
    cards: list[dict[str, Any]] = []
    for line in aplay_l_output.splitlines():
        m = re.match(r"^card\s+(\d+):\s+([^[]+?)\s*\[([^\]]*)\],\s*device\s+(\d+):\s*(.*)$", line)
        if not m:
            continue
        card_num = int(m.group(1))
        short_name = m.group(2).strip()
        long_name = m.group(3).strip()
        dev_num = int(m.group(4))
        desc = m.group(5).strip()
        cards.append({
            "card": card_num,
            "device": dev_num,
            "alsa_id": f"plughw:{card_num},{dev_num}",
            "label": f"{short_name} [{long_name}] {desc}",
            "raw": line,
        })
    return cards


def _select_playback_device_from_output(
    aplay_l_output: str,
    aplay_cap_l_output: str = "",
) -> tuple[str | None, str]:
    """Select the best ALSA playback device from `aplay -l` (+ optional `aplay -L`).

    Returns `(alsa_device, source_tag)` with priority:
      1. Real external USB audio playback device (excluding Microchip USB Hub stub & Tegra/HDMI/APE)
      2. Other non-Tegra / non-HDMI / non-APE / non-Hub hardware playback device (e.g. I2S/PCIe/BT)
      3. Software route (`pulse` / `pipewire` / `default`) if advertised in `aplay -L`
      4. Onboard Hub stub (`plughw:X,Y`) only as last resort
    """
    cards = _parse_aplay_cards(aplay_l_output)

    usb_real: list[str] = []
    other_hw: list[str] = []
    hub_fallback: list[str] = []

    for c in cards:
        low = c["raw"].lower()
        if _is_internal_skip_line(low):
            continue
        if _is_hub_audio_line(low):
            hub_fallback.append(c["alsa_id"])
            continue
        if any(k in low for k in ("usb", "uac", "speaker", "headset", "audio")):
            usb_real.append(c["alsa_id"])
        else:
            other_hw.append(c["alsa_id"])

    if usb_real:
        return usb_real[0], "external_usb"
    if other_hw:
        return other_hw[0], "hardware_audio"

    # Check software ALSA routes (pulse / pipewire / default)
    pcm_names = {
        line.strip()
        for line in aplay_cap_l_output.splitlines()
        if line and not line[0].isspace()
    }
    for route in ("pulse", "pipewire", "default"):
        if route in pcm_names:
            return route, f"alsa_{route}"

    if hub_fallback:
        return hub_fallback[0], "usb_hub_fallback"
    return ("default", "alsa_default_fallback") if cards else (None, "none")


def discover_playback_device(
    *,
    run_cmd: Callable[[list[str]], str] | None = None,
) -> tuple[str | None, str]:
    """Auto-discover the best available ALSA playback device.

    Returns `(alsa_device, source_tag)`. Never raises.
    """
    def _exec(cmd: list[str]) -> str:
        if run_cmd is not None:
            return run_cmd(cmd)
        return subprocess.check_output(cmd, text=True, timeout=4, stderr=subprocess.DEVNULL)

    try:
        out_l = _exec(["aplay", "-l"])
    except Exception:
        return None, "probe_failed"

    try:
        out_cap_l = _exec(["aplay", "-L"])
    except Exception:
        out_cap_l = ""

    return _select_playback_device_from_output(out_l, out_cap_l)


class SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        ros2: Any = None,
        *,
        discover_fn: Callable[[], tuple[str | None, str]] | None = None,
    ):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._discover = discover_fn or discover_playback_device
        self._sample_rate = int(self._cfg.get("sample_rate", 16000))
        self._channels = int(self._cfg.get("channels", 1))
        self._idle_close_s = max(0.5, float(self._cfg.get("idle_close_s", 2.0)))

        self._lock = threading.RLock()
        self._proc_lock = threading.Lock()
        self._state = "idle"
        self._input_topic: str | None = None
        self._node = None
        self._sub = None
        self._queue: queue.Queue[bytes | None] = queue.Queue(maxsize=64)
        self._proc: subprocess.Popen | None = None
        self._active_device: str | None = None
        self._active_source: str = "none"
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
                "Omni ALSA 扬声器播放卡片（接收 audio/pcm-16k 音频流，无需手动配置，"
                "自动探测并优先选择可用外接 USB 扬声器，支持热插拔自动切换，可直接对接 Perception TTS）"
            ),
            "topic_in": [{"format": "audio/pcm-16k"}],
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
                    "info":  {"params": [], "description": "Inspect playback state and auto-detected speaker"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._stop_session()

    def _close_proc(self, *, drain: bool = False) -> None:
        with self._proc_lock:
            proc = self._proc
            self._proc = None
        if proc is None:
            return
        try:
            if proc.stdin:
                proc.stdin.close()
        except Exception:
            pass
        if drain:
            try:
                proc.wait(timeout=1.5)
                return
            except Exception:
                pass
        try:
            proc.terminate()
            proc.wait(timeout=0.5)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=0.5)
            except Exception:
                pass

    def _clear_queue_and_proc(self) -> None:
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                break
        self._close_proc(drain=False)

    def _ensure_aplay(self) -> subprocess.Popen | None:
        with self._proc_lock:
            if self._stop_event.is_set():
                return None
            if self._proc is not None and self._proc.poll() is None:
                return self._proc

        device, source = self._discover()
        with self._lock:
            self._active_device = device
            self._active_source = source
        if not device:
            self._last_error = "No usable ALSA playback device detected"
            return None
        if self._stop_event.is_set():
            return None

        try:
            proc = subprocess.Popen(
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
        except Exception as exc:
            self._last_error = f"aplay start failed on {device}: {exc}"
            return None

        stale_proc: subprocess.Popen | None = None
        with self._proc_lock:
            if self._stop_event.is_set():
                stale_proc = proc
                proc = None
            else:
                stale_proc = self._proc
                self._proc = proc
                self._last_error = None
        if stale_proc is not None:
            try:
                if stale_proc.stdin:
                    stale_proc.stdin.close()
                stale_proc.terminate()
                stale_proc.wait(timeout=0.5)
            except Exception:
                try:
                    stale_proc.kill()
                    stale_proc.wait(timeout=0.5)
                except Exception:
                    pass
        return proc

    def _worker_loop(self) -> None:
        last_chunk_mono = time.monotonic()
        while not self._stop_event.is_set():
            try:
                chunk = self._queue.get(timeout=0.5)
            except queue.Empty:
                # Release ALSA device after idle gap so newly hot-plugged USB speakers
                # are auto-discovered on the next utterance.
                with self._proc_lock:
                    has_proc = self._proc is not None
                if has_proc and (time.monotonic() - last_chunk_mono) >= self._idle_close_s:
                    self._close_proc(drain=True)
                continue
            if chunk is None:
                break
            last_chunk_mono = time.monotonic()
            proc = self._ensure_aplay()
            if proc is None or proc.stdin is None:
                continue
            try:
                proc.stdin.write(chunk)
                proc.stdin.flush()
                self._chunks_played += 1
            except Exception as exc:
                self._last_error = f"aplay write failed on {self._active_device}: {exc}"
                self._close_proc(drain=False)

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
        device, source = self._discover()
        with self._lock:
            self._active_device = device
            self._active_source = source

        if not input_topic:
            return {
                "state": "ready",
                "alsa_device": device,
                "device_source": source,
                "note": "No input_topic bound yet",
            }

        self._stop_session()
        with self._lock:
            self._input_topic = input_topic
            self._active_device = device
            self._active_source = source
            self._last_error = None if device else "No ALSA playback device detected yet (will auto-detect on audio)"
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
            target=self._worker_loop, daemon=True, name="omni_speaker_worker"
        )
        self._worker.start()
        return {
            "state": "ready",
            "input_topic": input_topic,
            "alsa_device": device,
            "device_source": source,
        }

    def _stop_session(self) -> None:
        self._stop_event.set()
        self._clear_queue_and_proc()
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        if self._worker is not None:
            self._worker.join(timeout=1.5)
            self._worker = None
        # Final sweep after worker exits so no in-flight _ensure_aplay() can leak an aplay process
        self._close_proc(drain=False)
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
            topic = args.get("input_topic") or (args.get("input_topics") or [None])[0] or self._input_topic
            return self._start_session(topic)
        if action == "stop":
            self._stop_session()
            return {"state": "idle"}
        if action == "clear":
            return self.clear_playback()
        if action == "info":
            device, source = self._discover()
            with self._lock:
                self._active_device = device
                self._active_source = source
                return {
                    "state": self._state,
                    "input_topic": self._input_topic,
                    "topic_in": [{"format": "audio/pcm-16k"}],
                    "alsa_device": device,
                    "device_source": source,
                    "chunks_played": self._chunks_played,
                    "last_error": self._last_error,
                }
        return None
