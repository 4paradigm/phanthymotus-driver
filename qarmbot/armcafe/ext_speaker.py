"""Multi-instance external speaker: canvas AudioChunk -> host PulseAudio sink.

The card mirrors ``ext_mic``: the bundle registers one tool, every canvas
instance selects its own PulseAudio sink, and only an explicit instance
``start`` opens it. Audio arrives as ``audio_msgs/msg/AudioChunk`` on the
wired input topic and is streamed to ``paplay``; the host audio server
resamples and mixes. Placing the card on the canvas plays nothing.
"""

from __future__ import annotations

import logging
import math
import os
import queue
import re
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from common.vendor_runtime import action_schema

FORMAT = "audio/pcm-16k"
_FORMATS = (FORMAT, "pcm_16k_16bit_mono")
_EOF_MAGIC = b"\x01\x00\xff\xff\x01\x00\xff\xff"
_MAX_CHUNK_BYTES = 32000
_LATENCY_MSEC = 40
_LIST_TIMEOUT_SEC = 0.6
_LIST_TTL_SEC = 3.0
_PROBE_SEC = 1.5
_CMD_TIMEOUT_SEC = 3.0
_QUEUE_CHUNKS = 50
_STOP_JOIN_SEC = 2.0
_LOG = logging.getLogger(__name__)


def _sinks(text: str) -> dict[str, dict]:
    """Parse LC_ALL=C ``pactl list sinks`` output into selectable output devices.

    A sink that does not report ``device.class`` counts as ``sound``, as in
    ``engineai/t800/ext_mic.py``; virtual sinks such as ``auto_null`` report
    ``abstract`` and are left out.
    """
    devices = {}
    for block in re.split(r"(?m)^Sink #", text)[1:]:
        number, _, body = block.partition("\n")
        fields = dict(re.findall(r"(?m)^[ \t]*(Name|Description|Mute):[ \t]+(.+)$", body))
        props = dict(re.findall(r'(?m)^[ \t]*([\w.]+)[ \t]*=[ \t]*"([^"]*)"', body))
        name = fields.get("Name", "").strip()
        if not number.strip().isdigit() or not name or props.get("device.class", "sound") != "sound":
            continue
        devices[name] = {
            "index": name,
            "name": props.get("device.description") or fields.get("Description") or name,
            "sink_id": int(number),
            "muted": {"yes": True, "no": False}.get(fields.get("Mute", "").strip()),
        }
    return devices


def _pactl(*args, timeout=_CMD_TIMEOUT_SEC):
    return subprocess.run(
        ["pactl", *args], env={**os.environ, "LC_ALL": "C"}, timeout=timeout,
        capture_output=True, check=True, encoding="utf-8", errors="replace",
    ).stdout


def _discover(*, timeout=_LIST_TIMEOUT_SEC):
    return _sinks(_pactl("list", "sinks", timeout=timeout))


def _spawn_player(sink: str):
    return subprocess.Popen(
        ["paplay", f"--device={sink}", "--raw", "--format=s16le", "--rate=16000", "--channels=1",
         f"--latency-msec={_LATENCY_MSEC}"],
        env={**os.environ, "LC_ALL": "C"}, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE, bufsize=0,
    )


def _write_all(stream, data: bytes) -> None:
    view = memoryview(data)
    while view:
        view = view[stream.write(view):]


def _close(stream) -> None:
    try:
        stream.close()
    except Exception:
        pass


def _terminate(process) -> None:
    try:
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=0.5)
    except Exception:
        try:
            if process.poll() is None:
                process.kill()
            process.wait(timeout=0.5)
        except Exception:
            pass


def _player_error(process) -> str:
    """Exit details of a dead player; empty while it is still running."""
    if process is None:
        return "paplay was not started"
    code = process.poll()
    if code is None:
        return ""
    detail = ""
    try:
        if process.stderr is not None:
            detail = process.stderr.read().decode("utf-8", "replace").strip().replace("\n", " ")[:200]
    except Exception:
        detail = ""
    return f"paplay exited with code {code}" + (f": {detail}" if detail else "")


def _short(exc: Exception) -> str:
    detail = getattr(exc, "stderr", None)
    text = detail if isinstance(detail, str) and detail.strip() else str(exc)
    return f"{type(exc).__name__}: {text.strip().replace(chr(10), ' ')[:160]}"


def _error(message: str) -> dict:
    return {"state": "error", "error": message, "message": message}


def _volume_level(value: Any) -> int:
    """The volume as an integer from 0 to 100; anything else is a ValueError."""
    message = "volume must be an integer from 0 to 100"
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    if isinstance(value, float) and (not math.isfinite(value) or not value.is_integer()):
        raise ValueError(message)
    if not 0 <= value <= 100:
        raise ValueError(message)
    return int(value)


def _alive(play: "_Playback | None") -> bool:
    return play is not None and play.thread is not None and play.thread.is_alive()


@dataclass
class _Playback:
    device: str
    topic: str
    cancel: threading.Event = field(default_factory=threading.Event)
    buffer: queue.Queue = field(default_factory=lambda: queue.Queue(maxsize=_QUEUE_CHUNKS))
    process: subprocess.Popen | None = None
    node: Any = None
    subscription: Any = None
    thread: threading.Thread | None = None
    gate: threading.Lock = field(default_factory=threading.Lock)
    released: bool = False
    pending_restart: bool = False
    chunks: int = 0
    dropped: int = 0
    last_chunk: float = 0.0
    error: str = ""


class ExtSpeakerPlugin:
    """The bundle registers the tool; only an explicit instance start opens a sink."""

    def __init__(self, ros2, *, tools_changed: Callable[[], None] | None = None):
        self._ros = ros2
        self._tools_changed = tools_changed
        self._lock = threading.RLock()
        self._guards: dict[str, threading.RLock] = {}
        self._devices: dict[str, dict] = {}
        self._listed = False
        self._probe_error = ""
        self._next_refresh = 0.0
        self._selection: dict[str, str] = {}
        self._playbacks: dict[str, _Playback] = {}
        self._closed = False

    def start(self) -> None:
        with self._lock:
            self._closed = False
        self.refresh_devices()

    def stop(self) -> None:
        with self._lock:
            self._closed = True
            keys = list(self._playbacks)
        for key in keys:
            with self._guard(key):
                self._stop_instance(key)

    def refresh_devices(self):
        with self._lock:
            now = time.monotonic()
            if now < self._next_refresh:
                return
            self._next_refresh = now + _LIST_TTL_SEC
        self._probe(_LIST_TIMEOUT_SEC)

    def _probe(self, timeout):
        try:
            devices, error = _discover(timeout=timeout), ""
        except (OSError, subprocess.SubprocessError) as exc:
            devices, error = {}, f"PulseAudio discovery failed: {_short(exc)}"
        with self._lock:
            changed = self._listed and sorted(devices) != sorted(self._devices)
            self._listed = True
            self._devices, self._probe_error = devices, error
        if changed and self._tools_changed is not None:
            try:
                self._tools_changed()
            except Exception:
                pass
        return devices, error

    def get_tool(self) -> dict:
        with self._lock:
            options = [{"const": key, "title": f"{dev['name']} ({key})"}
                       for key, dev in self._devices.items()]
        schema = action_schema({
            "start": (["input_topic"], "订阅画布连接的单声道 PCM S16LE/16kHz AudioChunk，播放到所选扬声器。"),
            "stop": ([], "停止本实例播放并释放订阅。"),
            "info": ([], "读取播放状态、缓冲与计数。"),
            "get_volume": ([], "读取所选扬声器的系统音量，0–100。"),
            "set_volume": (["volume"], "设置所选扬声器的系统音量，0–100。"),
        }, {
            "input_topic": {
                "type": "string",
                "description": "绝对 ROS topic，以 / 开头；接收单声道 S16LE/16000Hz 的 audio_msgs/msg/AudioChunk。",
            },
            "volume": {"type": "integer", "minimum": 0, "maximum": 100, "description": "扬声器系统音量，0–100。"},
        })
        schema["x-resource"] = "mouth"
        return {
            "name": "ext_speaker",
            "type": "actuator",
            "multiInstance": True,
            "description": "外接扬声器：按实例选择宿主机 PulseAudio 输出设备，订阅画布连接的 audio/pcm-16k 音频流并播放。",
            "inputSchema": schema,
            "configSchema": {"type": "object", "properties": {"device_index": {
                "type": "string", "scope": "instance",
                "description": "宿主机 PulseAudio 输出设备，运行中更改后下次启动生效。",
                "oneOf": options or [{"const": "", "title": "未检测到扬声器"}],
            }}},
            "topic_in": [{"format": FORMAT, "message_type": "audio_msgs/msg/AudioChunk"}],
        }

    def _guard(self, key: str) -> threading.RLock:
        with self._lock:
            return self._guards.setdefault(key, threading.RLock())

    def _ros_target(self):
        if self._ros.ctx_core is None:
            return self._ros.ctx_robot, self._ros.executor_robot
        return self._ros.ctx_core, self._ros.executor_core

    def dispatch(self, action: str, args: dict) -> dict:
        instance = args.get("instance_id", "")
        if not isinstance(instance, str) or (instance and not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_-]*", instance)):
            return _error("Invalid ext_speaker instance_id")
        key = instance
        action = "info" if action == "ext_speaker" else action
        if action in ("info", "status"):
            if action == "info":
                self.refresh_devices()
            return self._status(key, args.get("input_topic"))
        if not key and action != "config":
            return _error("ext_speaker requires instance_id")
        if action in ("get_volume", "set_volume"):
            return self._volume(key, action, args)
        device = args.get("device_index", "")
        if action in ("config", "start") and not isinstance(device, str):
            raise ValueError("device_index must be a PulseAudio sink name")
        with self._guard(key):
            if action == "start":
                return self._start(key, device, args.get("input_topic"))
            if action == "config":
                return self._configure(key, args)
            if action == "stop":
                return self._stop_instance(key)
        return _error(f"Unknown ext_speaker action: {action}")

    def _start(self, key: str, device: str, topic: Any) -> dict:
        if not isinstance(topic, str) or not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*", topic) or "//" in topic:
            return _error("start requires an absolute AudioChunk input_topic")
        with self._lock:
            if self._closed:
                return _error("ext_speaker is shutting down")
            current = self._playbacks.get(key)
            if _alive(current) and device and device != current.device:
                raise ValueError("Stop this instance before changing the speaker")
        devices, problem = self._probe(_PROBE_SEC)
        if problem:
            return _error(problem)
        with self._lock:
            if self._closed:
                return _error("ext_speaker is shutting down")
            pending = current is not None and current.pending_restart
            if pending:
                device = current.device
            elif not device:
                device = self._selection.get(key, self._selection.get("", ""))
            if not device:
                if len(devices) != 1:
                    return _error("Select a speaker" if devices else "No speaker detected")
                device = next(iter(devices))
            if device not in devices:
                return _error("Selected speaker is unavailable")
            if (current is not None and current.device == device and current.topic == topic
                    and not current.error and _alive(current)
                    and current.process is not None and current.process.poll() is None):
                return {"state": "ready", "instance_id": key, "input_topic": topic,
                        "device_index": device, "topic_in": [{"topic": topic, "format": FORMAT}]}
            if devices[device]["muted"]:
                return _error("Selected speaker is muted; unmute it on the host and start again")
            if any(other != key and p.device == device and (p.thread is None or p.thread.is_alive())
                   for other, p in self._playbacks.items()):
                return _error("Speaker is in use by another ext_speaker instance")
            play = _Playback(device, topic, pending_restart=pending)
            self._playbacks[key] = play
            if not pending:
                self._selection[key] = device
        self._release(current)
        try:
            play.process = _spawn_player(device)
        except OSError as exc:
            self._abandon(key, play)
            return _error(f"Cannot start paplay: {_short(exc)}")
        if play.process.poll() is not None:
            problem = _player_error(play.process)
            self._abandon(key, play)
            return _error(problem)
        try:
            self._subscribe(key, play)
        except Exception as exc:
            self._abandon(key, play)
            return _error(f"Audio subscription unavailable: {_short(exc)}")
        play.thread = threading.Thread(target=self._run, args=(play,), name=f"ext_speaker_{key}", daemon=True)
        play.thread.start()
        return {"state": "ready", "instance_id": key, "input_topic": topic, "device_index": device,
                "topic_in": [{"topic": topic, "format": FORMAT}]}

    def _abandon(self, key: str, play: _Playback) -> None:
        with self._lock:
            if self._playbacks.get(key) is play:
                del self._playbacks[key]
        self._release(play)

    def _configure(self, key: str, args: dict) -> dict:
        with self._lock:
            play = self._playbacks.get(key)
            ended = play is not None and play.thread is not None and not _alive(play)
            if ended:
                del self._playbacks[key]
        if ended:
            self._release(play)
        with self._lock:
            play = self._playbacks.get(key)
            if "device_index" in args:
                self._selection[key] = args["device_index"]
            elif _alive(play) and not play.pending_restart:
                self._selection[key] = play.device
            pending = _alive(play) and self._selection.get(key, play.device) != play.device
            if play is not None:
                play.pending_restart = pending
            return {"configured": True, "instance_id": key, "pending_restart": pending}

    def _stop_instance(self, key: str) -> dict:
        with self._lock:
            play = self._playbacks.pop(key, None)
        return self._release(play) if play is not None else {"state": "idle"}

    def _release(self, play: "_Playback | None") -> dict:
        if play is None:
            return {"state": "idle"}
        with play.gate:
            if not play.released:
                play.released = True
                self._teardown(play)
        thread = play.thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=_STOP_JOIN_SEC)
            if thread.is_alive():
                return _error("Speaker is still stopping")
        return {"state": "idle"}

    def _teardown(self, play: _Playback) -> None:
        play.cancel.set()
        process = play.process
        if process is not None:
            _close(process.stdin)
            _terminate(process)
        subscription, node = play.subscription, play.node
        play.subscription = play.node = None
        if node is not None:
            if subscription is not None:
                try:
                    node.destroy_subscription(subscription)
                except Exception:
                    pass
            try:
                self._ros_target()[1].remove_node(node)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass
        if process is not None:
            _close(process.stderr)

    def _subscribe(self, key: str, play: _Playback) -> None:
        from audio_msgs.msg import AudioChunk
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        context, executor = self._ros_target()
        node = Node(f"armcafe_ext_speaker_{key.replace('-', '_')}", context=context)
        play.node = node
        executor.add_node(node)
        play.subscription = node.create_subscription(
            AudioChunk, play.topic, lambda msg, target=play: self._chunk(msg, target),
            QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))

    def _chunk(self, message, play: _Playback) -> None:
        if play.cancel.is_set() or play.error:
            return
        pcm = bytes(message.data)
        if not pcm or pcm == _EOF_MAGIC:
            return
        if getattr(message, "format", FORMAT) not in _FORMATS or len(pcm) % 2 or len(pcm) > _MAX_CHUNK_BYTES:
            play.error = "expected mono PCM S16LE/16kHz AudioChunk, maximum one second per chunk"
            play.cancel.set()
            return
        if self._enqueue(play, pcm):
            play.last_chunk = time.monotonic()

    @staticmethod
    def _enqueue(play: _Playback, pcm: bytes) -> bool:
        try:
            play.buffer.put_nowait(pcm)
            return True
        except queue.Full:
            try:
                play.buffer.get_nowait()
            except queue.Empty:
                pass
            try:
                play.buffer.put_nowait(pcm)
            except queue.Full:
                return False
            play.dropped += 1
            return True

    def _run(self, play: _Playback) -> None:
        try:
            while not play.cancel.is_set():
                try:
                    pcm = play.buffer.get(timeout=0.1)
                except queue.Empty:
                    pcm = None
                if play.cancel.is_set():
                    return
                process = play.process
                if process is None or process.poll() is not None:
                    raise RuntimeError(_player_error(process) or "paplay is not running")
                if pcm is None:
                    continue
                try:
                    _write_all(process.stdin, pcm)
                except OSError as exc:
                    raise RuntimeError(_player_error(process) or f"paplay write failed: {exc}") from exc
                play.chunks += 1
        except Exception as exc:
            if not play.cancel.is_set():
                play.error = str(exc) or type(exc).__name__
                _LOG.error("ext_speaker playback ended: %s", play.error)
        finally:
            if play.error:
                self._release(play)

    def _volume(self, key: str, action: str, args: dict) -> dict:
        value = args.get("volume")
        if action == "set_volume":
            _volume_level(value)
        with self._guard(key), self._lock:
            play = self._playbacks.get(key)
            device = play.device if play is not None and (play.thread is None or _alive(play)) else \
                self._selection.get(key, self._selection.get("", ""))
        if not device:
            return _error("Select a speaker before reading or changing its volume")
        try:
            if action == "set_volume":
                _pactl("set-sink-volume", device, f"{int(value)}%")
            match = re.search(r"(\d+)%", _pactl("get-sink-volume", device))
        except (OSError, subprocess.SubprocessError) as exc:
            return _error(f"Speaker volume unavailable: {_short(exc)}")
        if match is None:
            return _error("Cannot parse pactl volume output")
        return {"state": "ready" if _alive(play) else "idle", "device_index": device, "volume": int(match.group(1))}

    def _status(self, key: str, input_topic: Any = None) -> dict:
        with self._lock:
            play = self._playbacks.get(key)
            state = "idle"
            if play is not None:
                if play.error:
                    state = "error"
                elif play.thread is None:
                    state = "starting"
                else:
                    state = "playing" if time.monotonic() - play.last_chunk < 0.3 else "ready"
            topic = play.topic if play is not None else ""
            if not topic and isinstance(input_topic, str) and "//" not in input_topic \
                    and re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*", input_topic):
                topic = input_topic
            result = {
                "state": state,
                "instance_id": key,
                "input_topic": topic,
                "topic_in": [{"topic": topic, "format": FORMAT}] if topic else [],
                "device_index": play.device if play is not None
                else self._selection.get(key, self._selection.get("", "")),
                "available_devices": list(self._devices.values()),
                "pending_restart": play is not None and play.pending_restart,
                "chunks_played": play.chunks if play is not None else 0,
                "dropped": play.dropped if play is not None else 0,
                "queued_chunks": play.buffer.qsize() if play is not None else 0,
                "active_instances": sorted(k for k, p in self._playbacks.items() if p.thread is None or _alive(p)),
                "last_error": play.error if play is not None else "",
                "format": FORMAT,
            }
            if play is not None and play.error:
                result["error"] = play.error
            if self._probe_error:
                result["discovery_error"] = self._probe_error
            return result
