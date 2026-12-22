"""On-demand, per-card USB audio for the T800's existing PulseAudio server."""

from __future__ import annotations

import logging
import os
import re
import select
import subprocess
import threading
import time
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field

_FORMAT = "audio/pcm-16k"
_FRAME_BYTES = 1024  # 512 mono samples, S16_LE
_FRAME_NS = 32_000_000
_PROBE_SEC = 1.5  # Estimated startup discovery budget, independent of the list cache.
_LIST_TIMEOUT_SEC = 0.6
_LIST_TTL_SEC = 3.0
_MUTE_SEC = 0.6  # Three restore calls plus pipe teardown share the 4.5 s stop join.
_FIRST_FRAME_SEC = 3.0  # Estimated limit for both startup and gaps between complete frames.


def _usb_inputs(text: str) -> dict[str, dict]:
    """Parse LC_ALL=C pactl output, including releases without JSON support."""
    devices = {}
    for block in re.split(r"(?m)^Source #", text)[1:]:
        number, _, body = block.partition("\n")
        fields = dict(re.findall(r"(?m)^[ \t]*(Name|Description|Mute):[ \t]+(.+)$", body))
        props = dict(re.findall(r'(?m)^\s*([\w.]+)\s+=\s+"([^"]*)"', body))
        name = fields.get("Name", "").strip()
        if (not number.strip().isdigit() or not name.startswith("alsa_input.")
                or name.endswith(".monitor") or props.get("device.class", "sound") != "sound"):
            continue
        if props.get("device.bus") != "usb" and not name.startswith("alsa_input.usb-"):
            continue
        # The T800's built-in XF array is itself a USB sound card.
        if (props.get("device.product.name") == "AIUI-USB-MC"
                or name.startswith("alsa_input.usb-XF_AIUI-USB-MC")):
            continue
        label = props.get("device.product.name") or fields.get("Description") or name
        devices[name] = {"index": name, "name": label, "source_id": int(number),
                         "muted": {"yes": True, "no": False}.get(fields.get("Mute", "").strip())}
    return devices


def _pactl(*args, timeout=_MUTE_SEC):
    return subprocess.run(
        ["pactl", *args], env={**os.environ, "LC_ALL": "C"},
        timeout=timeout, capture_output=True, check=True, encoding="utf-8", errors="replace",
    ).stdout


def _discover(*, timeout=_PROBE_SEC) -> dict[str, dict]:
    return _usb_inputs(_pactl("list", "sources", timeout=timeout))


@contextmanager
def _pipe(command):
    process = subprocess.Popen(
        command, env={**os.environ, "LC_ALL": "C"}, bufsize=0,
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
    )
    try:
        yield process.stdout
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        process.stdout.close()


def _frames(audio, events, source_id: int, cancel: threading.Event):
    """Stop on source removal, even if PulseAudio moves the stream to another input."""
    remove = f"Event 'remove' on source #{source_id}".encode()
    event_buf = b""
    buf = bytearray()
    last = time.monotonic()
    while not cancel.is_set():
        ready, _, _ = select.select([events, audio], [], [], 0.1)
        if events in ready:
            chunk = events.read(8192)
            if not chunk:
                raise RuntimeError("PulseAudio device monitor disconnected")
            *lines, event_buf = (event_buf + chunk).split(b"\n")
            if remove in lines:
                raise RuntimeError("USB microphone disconnected")
        if audio in ready:
            data = audio.read(_FRAME_BYTES - len(buf))
            if not data:
                raise RuntimeError("parec exited or the microphone disconnected")
            buf.extend(data)
            if len(buf) == _FRAME_BYTES:
                last = time.monotonic()
                yield bytes(buf)
                buf.clear()
        if time.monotonic() - last >= _FIRST_FRAME_SEC:
            raise RuntimeError("No complete audio frame from USB microphone")


@contextmanager
def _output(ros2, suffix, topic):
    from audio_msgs.msg import AudioChunk
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    node = Node(f"t800_ext_mic_{suffix}", context=ros2.ctx_core)
    try:
        qos = QoSProfile(depth=3, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        publisher = node.create_publisher(AudioChunk, topic, qos)

        def publish(frame):
            msg = AudioChunk()
            # Estimate first-sample time from receipt of a full 32 ms packet.
            stamp = time.time_ns() - _FRAME_NS
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            msg.format = _FORMAT
            msg.data = list(frame)
            publisher.publish(msg)

        yield publish
    finally:
        # This standalone publisher has no callbacks or executor registration.
        node.destroy_node()


@dataclass
class _Capture:
    device: str
    auto_unmute: bool = False
    pending_restart: bool = False
    restore_error: str = ""
    cancel: threading.Event = field(default_factory=threading.Event)
    ready: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None
    claimed: bool = False
    chunks: int = 0
    last_frame: float | None = None
    error: str = ""


def _error(message):
    return {"state": "error", "error": message, "message": message}


class ExtMicPlugin:
    """The bundle registers the tool; only an explicit instance start opens audio."""

    def __init__(self, config: dict, namespace: str, ros2):
        self._ros = ros2
        self._namespace = namespace
        self._lock = threading.RLock()
        self._devices = {}
        self._probe_error = ""
        self._next_refresh = 0.0
        self._selection: dict[str, str] = {}
        self._auto_unmute: dict[str, bool] = {}
        self._captures: dict[str, _Capture] = {}
        self._closed = False

    def refresh_devices(self):
        # A Core ping lists tools and then queries info. Coalesce concurrent
        # calls and cache even a timeout so an unavailable server is probed once.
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
            devices, error = {}, f"PulseAudio discovery failed: {exc}"
        with self._lock:
            self._devices, self._probe_error = devices, error
        return devices, error

    def start(self):
        with self._lock:
            self._closed = False

    def stop(self):
        with self._lock:
            self._closed = True
            running = list(self._captures.values())
            for capture in running:
                capture.cancel.set()
        for capture in running:
            capture.thread.join(timeout=_FIRST_FRAME_SEC + _PROBE_SEC)
        with self._lock:
            for key, capture in list(self._captures.items()):
                if not capture.thread.is_alive() and not capture.restore_error:
                    self._captures.pop(key)

    def get_tool(self) -> dict:
        # The bundle also calls this on unrelated motion/stop dispatches. No I/O here.
        with self._lock:
            options = [{"const": key, "title": f"{dev['name']} ({key})"}
                       for key, dev in self._devices.items()]
        return {
            "name": "ext_mic", "type": "sensor", "multiInstance": True,
            "description": "T800 外接 USB 麦克风，按实例发布 16 kHz 单声道 PCM 音频。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {"action": {"type": "string", "enum": ["start", "stop", "info"]}},
            },
            "configSchema": {"type": "object", "properties": {
                "device_index": {
                    "type": "string", "scope": "instance", "description": "T800 USB 音频输入，运行中更改后下次启动生效。",
                    "oneOf": options or [{"const": "", "title": "未检测到 USB 麦克风"}],
                },
                "auto_unmute": {
                    "type": "boolean", "scope": "instance", "default": False,
                    "title": "启动时自动解除静音",
                    "description": "下次启动时临时解除所选麦克风的系统静音，停止后恢复。其他使用该音源的程序也能听到声音。",
                },
            }},
            "topic_in": [], "topic_out": [{"format": _FORMAT, "desc": "外接麦克风音频"}],
        }

    def _topic(self, key):
        suffix = key.replace("-", "_")
        return f"/{self._namespace}/ext_mic/{suffix}/audio" if key else ""

    def _status(self, key, *, starting=None):
        with self._lock:
            cap = self._captures.get(key)
            if starting is not None:
                if cap is not starting or cap.cancel.is_set():
                    return _error("USB microphone start cancelled")
                if cap.error:
                    return _error(cap.error)
            state = "idle"
            if cap and cap.error:
                state = "error"
            elif cap and cap.thread.is_alive():
                state = "running" if cap.chunks else "starting"
                if cap.cancel.is_set():
                    state = "stopping"
            result = {
                "state": state, "topic_in": [],
                "topic_out": [{"topic": self._topic(key), "format": _FORMAT}],
                "available_devices": list(self._devices.values()),
                "device_index": cap.device if cap else self._selection.get(key, self._selection.get("", "")),
                "auto_unmute": cap.auto_unmute if cap else self._auto_unmute.get(key, False),
                "pending_restart": bool(cap and cap.pending_restart),
                "chunks_published": cap.chunks if cap else 0,
                "age_sec": time.monotonic() - cap.last_frame if cap and cap.last_frame else None,
                "active_instances": [k for k, c in self._captures.items() if c.thread.is_alive()],
                "last_error": cap.error if cap else "",
            }
            if self._probe_error:
                result["discovery_error"] = self._probe_error
            if cap and cap.error:
                result["error"] = cap.error
            return result

    def _mute_state(self, cap, source_id):
        # The same USB device name can be reused after a disconnect.
        devices = _discover(timeout=_MUTE_SEC)
        with self._lock:
            self._devices = devices
            self._probe_error = ""
        source = devices.get(cap.device)
        if not source or source["source_id"] != source_id:
            raise RuntimeError("USB microphone disconnected or replaced")
        if source["muted"] is None:
            raise RuntimeError("Cannot determine USB microphone mute state")
        return source["muted"]

    def _restore_mute(self, cap, source_id):
        try:
            if not self._mute_state(cap, source_id):
                _pactl("set-source-mute", str(source_id), "1")
                if not self._mute_state(cap, source_id):
                    raise RuntimeError("source is still unmuted")
        except Exception as exc:
            cap.restore_error = f"Could not restore USB microphone mute: {exc}"
            logging.getLogger(__name__).error("%s", cap.restore_error)

    def _run(self, key, cap):
        try:
            # Never use a selector snapshot to open or unmute a device.
            devices, error = self._probe(_PROBE_SEC)
            if cap.cancel.is_set():
                return
            if error:
                raise RuntimeError(error)
            with self._lock:
                if cap.cancel.is_set():
                    return
                if not cap.device:
                    if len(devices) != 1:
                        raise RuntimeError("Select a USB microphone" if devices else "No USB microphone detected")
                    cap.device = next(iter(devices))
                if cap.device not in devices:
                    raise RuntimeError("Selected USB microphone is unavailable")
                if any(c is not cap and c.claimed and c.device == cap.device and c.thread.is_alive()
                       for c in self._captures.values()):
                    raise RuntimeError("USB microphone is in use by another ext_mic instance")
                cap.claimed = True
                # A config save may have overtaken the startup probe.
                if not cap.pending_restart:
                    self._selection[key] = cap.device
            with ExitStack() as stack:
                events = stack.enter_context(_pipe(["pactl", "subscribe"]))
                if cap.cancel.is_set():
                    return
                audio = stack.enter_context(_pipe([
                    "parec", f"--device={cap.device}", "--raw", "--format=s16le",
                    "--rate=16000", "--channels=1", "--latency-msec=50",
                ]))
                publish = stack.enter_context(_output(self._ros, key.replace("-", "_"), self._topic(key)))
                source_id = devices[cap.device]["source_id"]
                if cap.auto_unmute and self._mute_state(cap, source_id) and not cap.cancel.is_set():
                    # A timed-out command may already have taken effect.
                    stack.callback(self._restore_mute, cap, source_id)
                    _pactl("set-source-mute", str(source_id), "0")
                    if self._mute_state(cap, source_id):
                        raise RuntimeError("USB microphone is still muted")
                for frame in _frames(audio, events, source_id, cap.cancel):
                    if cap.cancel.is_set():
                        return
                    publish(frame)
                    with self._lock:
                        cap.chunks += 1
                        cap.last_frame = time.monotonic()
                        cap.ready.set()
        except Exception as exc:
            if not cap.cancel.is_set():
                with self._lock:
                    cap.error = str(exc) or type(exc).__name__
        finally:
            if cap.restore_error:
                with self._lock:
                    cap.error = cap.restore_error
            cap.ready.set()

    def dispatch(self, action: str, args: dict) -> dict:
        instance = args.get("instance_id", "")
        if not isinstance(instance, str) or (instance and not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_-]*", instance)):
            return _error("Invalid ext_mic instance_id")
        key = instance
        if action in ("info", "status"):
            if action == "info":
                self.refresh_devices()
            return self._status(key)
        device = args.get("device_index", "")
        if not key and action != "config":
            return _error("ext_mic requires instance_id")
        if action in ("config", "start") and not isinstance(device, str):
            raise ValueError("device_index must be a PulseAudio USB source name")
        if action in ("config", "start") and "auto_unmute" in args:
            if not key or not isinstance(args["auto_unmute"], bool):
                raise ValueError("auto_unmute requires an instance_id and a boolean")
        with self._lock:
            cap = self._captures.get(key)
            active = cap and cap.thread.is_alive()
            if action == "stop":
                if not cap:
                    return {"state": "idle"}
                cap.cancel.set()
            elif action in ("config", "start"):
                if self._closed:
                    return _error("ext_mic is shutting down")
                if action == "config":
                    # Save for the next start. The live capture owns its input and mute restoration.
                    auto_unmute = args.get("auto_unmute", False)
                    if "device_index" in args:
                        self._selection[key] = device
                    elif active and not cap.pending_restart:
                        self._selection[key] = cap.device
                    self._auto_unmute[key] = auto_unmute
                    if active:
                        cap.pending_restart = (self._selection[key], auto_unmute) != (cap.device, cap.auto_unmute)
                    else:
                        self._captures.pop(key, None)
                    return {"configured": True, "instance_id": instance,
                            "pending_restart": bool(active and cap.pending_restart)}
                auto_unmute = args.get("auto_unmute")
                if active and ((device and device != cap.device) or
                               (auto_unmute is not None and auto_unmute != cap.auto_unmute)):
                    raise ValueError("Stop this instance before changing the microphone or auto_unmute")
                if not active:
                    if any(other != key and c.thread.is_alive() and self._topic(other) == self._topic(key)
                           for other, c in self._captures.items()):
                        return _error("Another ext_mic instance already publishes on this topic")
                    saved_device = self._selection.get(key, self._selection.get("", ""))
                    if device and device != saved_device:
                        # A direct start on a different source must not inherit mic access.
                        self._auto_unmute.pop(key, None)
                    if auto_unmute is None:
                        auto_unmute = self._auto_unmute.get(key, False)
                    cap = _Capture(device or saved_device, auto_unmute)
                    cap.thread = threading.Thread(
                        target=self._run, args=(key, cap), name=f"ext_mic_{key}", daemon=True,
                    )
                    self._captures[key] = cap
                    cap.thread.start()
            else:
                return _error(f"Unknown ext_mic action: {action}")
        if action == "stop":
            cap.thread.join(timeout=_PROBE_SEC + _FIRST_FRAME_SEC)
            if cap.thread.is_alive():
                return _error("USB microphone is still stopping")
            with self._lock:
                if self._captures.get(key) is cap:
                    self._captures.pop(key)
            if cap.restore_error:
                return _error(cap.restore_error)
            return {"state": "idle"}
        if not cap.ready.wait(_PROBE_SEC + _FIRST_FRAME_SEC + 1):
            cap.cancel.set()
            return _error("USB microphone start timed out")
        return self._status(key, starting=cap)
