"""Multi-instance ``ext_mic`` (sensor) and ``ext_speaker`` (actuator) plugins for Jetson Orin.

Both cards support USB and Bluetooth audio peripherals through the shared
``AudioCoordinator`` (PulseAudio + BlueZ D-Bus), including in-dialog device
detection, Bluetooth audio filtering and pairing (``x-options-action: detect``),
and simultaneous full-duplex use of a single combo mic+speaker device.
"""

from __future__ import annotations

from array import array
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
import logging
import queue
import re
import select
import subprocess
import sys
import threading
import time
from typing import Any, Callable

from common.vendor_runtime import action_schema
from nvidia.jetson_orin.pulse_audio import AudioCoordinator, PulseEndpoint, parse_device_id

log = logging.getLogger(__name__)

PCM_FORMAT = "audio/pcm-16k"
MIC_FRAME_BYTES = 1024  # 512 mono samples @ 16 kHz, S16_LE = 32 ms
MIC_FRAME_NS = 32_000_000
FIRST_FRAME_TIMEOUT_S = 3.0
START_READY_WAIT_S = 2.0  # Keep synchronous MCP start calls under the ~3 s threshold.
LIST_CACHE_TTL_S = 3.0
# Stream end-of-utterance sentinel bytes emitted by upstream Agent Core / TTS cards
# (matches ubtrobot/cruzr_y1); never played as PCM samples.
EOF_MARKERS = frozenset({b"__EOF__", b"EOF"})

_INSTANCE_ID_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_-]{0,127}$")


def _validate_instance_id(instance_id: Any, *, allow_empty_default: bool = False) -> str:
    raw = str(instance_id or "").strip()
    if not raw:
        if allow_empty_default:
            return "default"
        raise ValueError("multiInstance 卡片必须提供有效的 instance_id")
    if not _INSTANCE_ID_RE.fullmatch(raw):
        raise ValueError(f"无效的 instance_id: {raw!r}")
    return raw


def validate_volume(value: Any) -> int:
    if isinstance(value, bool):
        raise ValueError("volume 必须是 0 到 100 之间的整数")
    if isinstance(value, str) and value.strip().isdigit():
        value = int(value.strip())
    elif isinstance(value, float) and value.is_integer():
        value = int(value)
    if not isinstance(value, int) or not 0 <= value <= 100:
        raise ValueError("volume 必须是 0 到 100 之间的整数")
    return value


def scale_pcm_s16le(raw: bytes, volume: int) -> bytes:
    """Scale mono S16_LE PCM stream by ``volume`` (0..100) using a perceptual curve.

    Uses a quadratic gain curve ``(volume / 100)^2`` so 50% sounds clearly quieter
    (-12 dB) while 100% is bit-exact passthrough and 0% is pure digital silence.
    """
    if volume >= 100:
        return raw
    if volume <= 0:
        return bytes(len(raw))
    gain_num = volume * volume  # 0..10000
    samples = array("h")
    samples.frombytes(raw)
    if sys.byteorder != "little":
        samples.byteswap()
    scaled = array("h", ((1 if s >= 0 else -1) * (abs(s) * gain_num // 10000) for s in samples))
    if sys.byteorder != "little":
        scaled.byteswap()
    return scaled.tobytes()


def _preserve_selected_option(
    options: list[dict[str, str]],
    selected: str,
    *,
    empty_title: str,
) -> list[dict[str, str]]:
    items = list(options)
    if selected and not any(opt["const"] == selected for opt in items):
        items.append({"const": selected, "title": f"已选设备（当前离线）: {selected}"})
    return items or [{"const": "", "title": empty_title}]


def _format_detect_help(role_label: str, diag: dict[str, Any], *, scanned_bt: bool) -> str:
    parts: list[str] = []
    usb_n = int(diag.get("usb_count", 0))
    bt_n = int(diag.get("bluetooth_count", 0))
    parts.append(f"已检测到 {usb_n} 台 USB、{bt_n} 台蓝牙{role_label}（插拔 USB 或开启蓝牙配对后自动刷新）")
    if scanned_bt or bt_n > 0:
        parts.append("选中未配对蓝牙设备后保存或启动将自动配对连接")
    if diag.get("pulse_error"):
        parts.append(f"PulseAudio 异常: {diag['pulse_error']}")
    if diag.get("bluetooth_error"):
        parts.append(f"蓝牙扫描提示: {diag['bluetooth_error']}")
    bt_host = diag.get("bluetooth_host") or {}
    for warn in bt_host.get("warnings") or ():
        parts.append(warn)
    return "；".join(parts)


@contextmanager
def _spawn_pipe(command: list[str], *, env: dict[str, str], user_kwargs: dict[str, int]):
    proc = subprocess.Popen(
        command,
        env=env,
        bufsize=0,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        **user_kwargs,
    )
    try:
        assert proc.stdout is not None
        yield proc.stdout
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=0.8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1.0)
        if proc.stdout is not None:
            try:
                proc.stdout.close()
            except Exception:
                pass


def _read_pcm_frames(audio_stream, events_stream, source_id: int, cancel: threading.Event):
    """Yield exact 1024-byte S16LE frames and abort immediately if the PulseAudio source is removed."""
    remove_marker = f"Event 'remove' on source #{source_id}".encode()
    event_buf = b""
    pcm_buf = bytearray()
    last_frame_at = time.monotonic()

    while not cancel.is_set():
        watch = [audio_stream] + ([events_stream] if events_stream is not None else [])
        ready, _, _ = select.select(watch, [], [], 0.1)
        if events_stream is not None and events_stream in ready:
            chunk = events_stream.read(4096)
            if not chunk:
                raise RuntimeError("PulseAudio 设备事件监听断开")
            *lines, event_buf = (event_buf + chunk).split(b"\n")
            if remove_marker in lines:
                raise RuntimeError("麦克风设备已断开或音频模式已变更")
        if audio_stream in ready:
            data = audio_stream.read(MIC_FRAME_BYTES - len(pcm_buf))
            if not data:
                raise RuntimeError("parec 已退出或麦克风已断开")
            pcm_buf.extend(data)
            if len(pcm_buf) == MIC_FRAME_BYTES:
                last_frame_at = time.monotonic()
                yield bytes(pcm_buf)
                pcm_buf.clear()
        if time.monotonic() - last_frame_at >= FIRST_FRAME_TIMEOUT_S:
            raise RuntimeError("超过 3 秒未收到完整 PCM 音频帧")


def _ros_core_context(ros2: Any) -> Any:
    return getattr(ros2, "ctx_core", None) or getattr(ros2, "ctx_robot", None)


def _ros_core_executor(ros2: Any) -> Any:
    return getattr(ros2, "executor_core", None) or getattr(ros2, "executor_robot", None)


@contextmanager
def _ros_mic_publisher(ros2: Any, suffix: str, topic: str):
    """Create a standalone ROS2 AudioChunk publisher on the Core DDS domain."""
    from audio_msgs.msg import AudioChunk
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    node_name = re.sub(r"[^a-zA-Z0-9_]", "_", f"jetson_ext_mic_{suffix}")[:64]
    node = Node(node_name, context=_ros_core_context(ros2))
    try:
        qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        pub = node.create_publisher(AudioChunk, topic, qos)

        def publish(frame: bytes) -> None:
            msg = AudioChunk()
            stamp = time.time_ns() - MIC_FRAME_NS
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            msg.format = PCM_FORMAT
            msg.data = list(frame)
            pub.publish(msg)

        yield publish
    finally:
        node.destroy_node()


@dataclass
class _MicCapture:
    instance_id: str
    device_id: str
    auto_unmute: bool = False
    endpoint: PulseEndpoint | None = None
    cancel: threading.Event = field(default_factory=threading.Event)
    ready: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None
    chunks: int = 0
    last_frame: float | None = None
    error: str = ""
    restore_mute: bool = False


class ExtMicPlugin:
    """Multi-instance external microphone sensor card (USB + Bluetooth -> ``audio/pcm-16k``)."""

    PREFIX = "ext_mic"
    CONFIG_KEYS = frozenset({"device_index", "auto_unmute"})

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str,
        ros2: Any,
        coordinator: AudioCoordinator,
        *,
        publisher_factory: Callable[..., Any] | None = None,
        capture_runner: Callable[[_MicCapture, Callable[[bytes], None]], None] | None = None,
    ) -> None:
        self._config = config or {}
        self._namespace = namespace
        self._ros = ros2
        self._coordinator = coordinator
        self._publisher_factory = publisher_factory or _ros_mic_publisher
        self._capture_runner = capture_runner
        self._lock = threading.RLock()
        self._options: list[dict[str, str]] = []
        self._devices: list[dict[str, Any]] = []
        self._last_diag: dict[str, Any] = {}
        self._help_text: str = "支持 USB 麦克风与蓝牙耳麦；插拔 USB 或开启蓝牙配对模式后自动刷新设备列表。"
        self._next_refresh: float = 0.0
        self._instance_cfg: dict[str, dict[str, Any]] = {}
        self._captures: dict[str, _MicCapture] = {}
        self._closed = False
        self._coordinator.add_change_listener(self._apply_coordinator_snapshot)

    def _apply_coordinator_snapshot(self) -> None:
        cached = self._coordinator.get_cached_role_devices("mic")
        if cached is None:
            self._refresh_cached(scan_bluetooth=False, force=True)
            return
        options, devices, diag = cached
        help_text = _format_detect_help("麦克风", diag, scanned_bt=False)
        with self._lock:
            self._options = options
            self._devices = devices
            self._last_diag = diag
            self._help_text = help_text
            self._next_refresh = time.monotonic() + LIST_CACHE_TTL_S

    def start(self) -> None:
        with self._lock:
            self._closed = False
        self._refresh_cached(scan_bluetooth=False, force=True)
        self._coordinator.acquire_monitor(self.PREFIX)

    def _stop_all_instances(self) -> None:
        with self._lock:
            captures = list(self._captures.values())
            for cap in captures:
                cap.cancel.set()
        for cap in captures:
            if cap.thread is not None:
                cap.thread.join(timeout=4.0)
        with self._lock:
            self._captures.clear()

    def stop(self) -> None:
        with self._lock:
            self._closed = True
        self._stop_all_instances()
        self._coordinator.release_monitor(self.PREFIX)

    def _refresh_cached(self, *, scan_bluetooth: bool = False, force: bool = False) -> tuple[list[dict[str, str]], list[dict[str, Any]], dict[str, Any]]:
        now = time.monotonic()
        with self._lock:
            if not force and not scan_bluetooth and now < self._next_refresh:
                return list(self._options), list(self._devices), dict(self._last_diag)
        options, devices, diag = self._coordinator.list_role_devices("mic", scan_bluetooth=scan_bluetooth)
        help_text = _format_detect_help("麦克风", diag, scanned_bt=scan_bluetooth)
        with self._lock:
            self._options = options
            self._devices = devices
            self._last_diag = diag
            self._help_text = help_text
            self._next_refresh = time.monotonic() + LIST_CACHE_TTL_S
        return options, devices, diag

    def get_tool(self) -> dict[str, Any]:
        with self._lock:
            options = list(self._options) or [{"const": "", "title": "未检测到可用麦克风（接入 USB 或开启蓝牙配对后自动刷新）"}]
            help_text = self._help_text
        actions = {
            "start": (["device_index", "auto_unmute"], "启动外接麦克风采集并发布 audio/pcm-16k 音频流"),
            "stop": ([], "停止外接麦克风采集并释放设备"),
            "info": ([], "查询麦克风运行状态、输出 topic 与可用设备"),
        }
        schema = action_schema(
            actions,
            {
                "device_index": {"type": "string", "description": "麦克风设备标识（usb:<source> 或 bt:<MAC>），留空使用实例配置或首台设备"},
                "auto_unmute": {"type": "boolean", "description": "启动时临时解除该音源静音，停止时恢复"},
            },
        )
        return {
            "name": self.PREFIX,
            "type": "sensor",
            "multiInstance": True,
            "description": "Jetson Orin 外接麦克风（USB / 蓝牙），按实例输出标准 16kHz 单声道 PCM 音频流（audio/pcm-16k）。",
            "inputSchema": schema,
            "configSchema": {
                "type": "object",
                "properties": {
                    "device_index": {
                        "type": "string",
                        "title": "麦克风设备（USB / 蓝牙）",
                        "scope": "instance",
                        "oneOf": options,
                        "description": help_text,
                        "x-options-action": "detect",
                    },
                    "auto_unmute": {
                        "type": "boolean",
                        "title": "启动时自动解除静音",
                        "scope": "instance",
                        "default": False,
                        "description": "启动采集时临时解除该麦克风的系统静音，停止后恢复。",
                    },
                },
            },
            "topic_in": [],
            "topic_out": [{"format": PCM_FORMAT, "desc": "外接麦克风 16kHz PCM 音频；具体实例 topic 由 info 返回"}],
        }

    def _topic(self, instance_id: str) -> str:
        if not instance_id:
            return ""
        return f"/{self._namespace}/{self.PREFIX}/{instance_id.replace('-', '_')}/audio"

    def _status(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            cap = self._captures.get(instance_id)
            cfg = dict(self._instance_cfg.get(instance_id, {}))
            devices = list(self._devices)
            diag = dict(self._last_diag)
        state = "idle"
        if cap is not None:
            if cap.error:
                state = "error"
            elif cap.thread is not None and cap.thread.is_alive():
                state = "stopping" if cap.cancel.is_set() else ("running" if cap.chunks > 0 else "starting")
        result: dict[str, Any] = {
            "state": state,
            "device_index": cfg.get("device_index", cap.device_id if cap else ""),
            "topic_in": [],
            "topic_out": [{"topic": self._topic(instance_id), "format": PCM_FORMAT, "desc": "外接麦克风音频"}],
            "available_devices": devices,
        }
        if cap is not None:
            result["chunks"] = cap.chunks
            result["last_frame_age_ms"] = (
                int((time.monotonic() - cap.last_frame) * 1000) if cap.last_frame is not None else None
            )
            if cap.endpoint is not None:
                result["pulse_device"] = cap.endpoint.pulse_name
                result["device_name"] = cap.endpoint.display_name
                result["transport"] = cap.endpoint.transport
            if cap.error:
                result["error"] = cap.error
        if diag.get("bluetooth_host"):
            result["bluetooth_host"] = diag["bluetooth_host"]
        return result

    def _run_capture(self, cap: _MicCapture) -> None:
        acquired = False
        try:
            endpoint = self._coordinator.acquire_mic(cap.device_id, cap.instance_id)
            acquired = True
            cap.endpoint = endpoint

            if cap.auto_unmute and endpoint.muted is True:
                self._coordinator.pulse.set_source_mute(endpoint.pulse_name, False)
                cap.restore_mute = True

            topic = self._topic(cap.instance_id)
            with self._publisher_factory(self._ros, cap.instance_id, topic) as publish:
                if self._capture_runner is not None:
                    def emit(frame: bytes) -> None:
                        publish(frame)
                        cap.chunks += 1
                        cap.last_frame = time.monotonic()
                        cap.ready.set()

                    self._capture_runner(cap, emit)
                else:
                    env = self._coordinator.pulse.subprocess_env()
                    user_kwargs = self._coordinator.pulse.subprocess_user_kwargs()
                    parec_cmd = [
                        "parec",
                        "--raw",
                        "--format=s16le",
                        "--rate=16000",
                        "--channels=1",
                        "--latency-msec=32",
                        f"--device={endpoint.pulse_name}",
                    ]
                    events_cmd = ["pactl", "subscribe"]
                    with ExitStack() as stack:
                        audio_stream = stack.enter_context(_spawn_pipe(parec_cmd, env=env, user_kwargs=user_kwargs))
                        events_stream = stack.enter_context(_spawn_pipe(events_cmd, env=env, user_kwargs=user_kwargs))
                        for frame in _read_pcm_frames(audio_stream, events_stream, endpoint.pulse_id, cap.cancel):
                            if cap.cancel.is_set():
                                break
                            publish(frame)
                            cap.chunks += 1
                            cap.last_frame = time.monotonic()
                            cap.ready.set()
        except Exception as exc:
            if not cap.cancel.is_set():
                cap.error = str(exc)
                log.warning("[ext_mic:%s] capture failed: %s", cap.instance_id, exc)
        finally:
            if cap.restore_mute and cap.endpoint is not None:
                try:
                    self._coordinator.pulse.set_source_mute(cap.endpoint.pulse_name, True)
                except Exception as exc:
                    log.debug("[ext_mic:%s] failed to restore mute: %s", cap.instance_id, exc)
            if acquired:
                self._coordinator.release_mic(cap.device_id, cap.instance_id)
            cap.ready.set()

    def _handle_detect(self, args: dict[str, Any]) -> dict[str, Any]:
        instance_id = str(args.get("instance_id") or "").strip()
        with self._lock:
            saved = dict(self._instance_cfg.get(instance_id, {}))
        selected = str(args.get("device_index", saved.get("device_index", "")) or "").strip()
        options, _, diag = self._refresh_cached(scan_bluetooth=True, force=True)
        final_options = _preserve_selected_option(
            options, selected, empty_title="未检测到可用麦克风（请接入 USB 或开启蓝牙后重试）"
        )
        help_text = _format_detect_help("麦克风", diag, scanned_bt=True)
        return {
            "options": {"device_index": final_options},
            "help": {"device_index": help_text},
        }

    def _handle_config(self, args: dict[str, Any]) -> dict[str, Any]:
        instance_id = _validate_instance_id(args.get("instance_id"), allow_empty_default=True)
        with self._lock:
            previous = dict(self._instance_cfg.get(instance_id, {}))
            updated = dict(previous)
            if "device_index" in args:
                updated["device_index"] = str(args.get("device_index") or "").strip()
            if "auto_unmute" in args:
                updated["auto_unmute"] = bool(args.get("auto_unmute"))
            self._instance_cfg[instance_id] = updated

        new_device = updated.get("device_index", "")
        device_changed = new_device != previous.get("device_index", "")
        result: dict[str, Any] = {"status": "ok", "adapter_ok": True}

        if new_device and device_changed:
            transport, _ = parse_device_id(new_device)
            if transport == "bluetooth":
                try:
                    bt_info = self._coordinator.trigger_bluetooth_pair_async(new_device)
                    if bt_info:
                        result["bluetooth"] = bt_info
                except Exception as exc:
                    result["status"] = "error"
                    result["error"] = str(exc)
                    # Keep adapter_ok=True so the user can re-run x-options-action `detect`.
                    result["adapter_ok"] = True
        return result

    def _stop_instance(self, instance_id: str) -> None:
        with self._lock:
            cap = self._captures.get(instance_id)
            if cap is None:
                return
            cap.cancel.set()
        if cap.thread is not None:
            cap.thread.join(timeout=4.0)
        with self._lock:
            if self._captures.get(instance_id) is cap:
                self._captures.pop(instance_id, None)

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if action == "detect":
            return self._handle_detect(args)
        if action == "config":
            return self._handle_config(args)

        if action == "info":
            instance_id = str(args.get("instance_id") or "").strip()
            if not instance_id:
                self._refresh_cached(scan_bluetooth=False)
            return self._status(instance_id)

        if action == "stop":
            instance_id = str(args.get("instance_id") or "").strip()
            if instance_id:
                self._stop_instance(instance_id)
                return self._status(instance_id)
            self._stop_all_instances()
            return {"state": "idle", "topic_in": [], "topic_out": []}

        if action == "start":
            instance_id = _validate_instance_id(args.get("instance_id"))
            with self._lock:
                if self._closed:
                    return {"state": "error", "error": "驱动正在停止"}
                saved = dict(self._instance_cfg.get(instance_id, {}))
                device_id = str(args.get("device_index") or saved.get("device_index") or "").strip()
                auto_unmute = bool(args.get("auto_unmute", saved.get("auto_unmute", False)))

            if not device_id:
                options, _, _ = self._refresh_cached(scan_bluetooth=False, force=True)
                if options:
                    device_id = options[0]["const"]
                else:
                    return {"state": "error", "error": "未配置麦克风设备且未检测到可用外接麦克风"}

            # Stop any existing capture for this instance before starting fresh.
            self._stop_instance(instance_id)
            with self._lock:
                self._instance_cfg.setdefault(instance_id, {}).update(
                    {"device_index": device_id, "auto_unmute": auto_unmute}
                )
                cap = _MicCapture(instance_id=instance_id, device_id=device_id, auto_unmute=auto_unmute)
                cap.thread = threading.Thread(
                    target=self._run_capture,
                    args=(cap,),
                    name=f"ext-mic-{instance_id}",
                    daemon=True,
                )
                self._captures[instance_id] = cap
                cap.thread.start()

            cap.ready.wait(timeout=START_READY_WAIT_S)
            status = self._status(instance_id)
            if status["state"] == "error":
                self._stop_instance(instance_id)
            elif status["state"] in ("starting", "running"):
                status["readiness"] = status["state"]
                status["state"] = "running"
            return status

        return None


@dataclass
class _SpeakerSession:
    instance_id: str
    device_id: str
    input_topic: str
    volume: int = 100
    endpoint: PulseEndpoint | None = None
    cancel: threading.Event = field(default_factory=threading.Event)
    ready: threading.Event = field(default_factory=threading.Event)
    pcm_queue: queue.Queue = field(default_factory=lambda: queue.Queue(maxsize=256))
    rebind_lock: threading.Lock = field(default_factory=threading.Lock)
    pending_rebind_sink: PulseEndpoint | None = None
    process: subprocess.Popen | None = None
    thread: threading.Thread | None = None
    ros_node: Any = None
    ros_sub: Any = None
    frames: int = 0
    dropped: int = 0
    bytes_written: int = 0
    last_frame: float | None = None
    error: str = ""
    acquired: bool = False
    started: bool = False


class ExtSpeakerPlugin:
    """Multi-instance external speaker actuator card (``audio/pcm-16k`` -> USB / Bluetooth)."""

    PREFIX = "ext_speaker"
    CONFIG_KEYS = frozenset({"device_index", "volume"})

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str,
        ros2: Any,
        coordinator: AudioCoordinator,
        *,
        subscriber_factory: Callable[[Any, str, str, Callable[[Any], None]], tuple[Any, Any]] | None = None,
        player_factory: Callable[[PulseEndpoint, _SpeakerSession], Any] | None = None,
    ) -> None:
        self._config = config or {}
        self._namespace = namespace
        self._ros = ros2
        self._coordinator = coordinator
        self._subscriber_factory = subscriber_factory
        self._player_factory = player_factory
        self._lock = threading.RLock()
        self._options: list[dict[str, str]] = []
        self._devices: list[dict[str, Any]] = []
        self._last_diag: dict[str, Any] = {}
        self._help_text: str = "支持 USB 扬声器与蓝牙音箱/耳机；插拔 USB 或开启蓝牙配对模式后自动刷新设备列表。"
        self._next_refresh: float = 0.0
        self._instance_cfg: dict[str, dict[str, Any]] = {}
        self._sessions: dict[str, _SpeakerSession] = {}
        self._closed = False
        self._coordinator.add_change_listener(self._apply_coordinator_snapshot)

    def _apply_coordinator_snapshot(self) -> None:
        cached = self._coordinator.get_cached_role_devices("speaker")
        if cached is None:
            self._refresh_cached(scan_bluetooth=False, force=True)
            return
        options, devices, diag = cached
        help_text = _format_detect_help("扬声器", diag, scanned_bt=False)
        with self._lock:
            self._options = options
            self._devices = devices
            self._last_diag = diag
            self._help_text = help_text
            self._next_refresh = time.monotonic() + LIST_CACHE_TTL_S

    def start(self) -> None:
        with self._lock:
            self._closed = False
        self._refresh_cached(scan_bluetooth=False, force=True)
        self._coordinator.acquire_monitor(self.PREFIX)

    def _stop_all_instances(self) -> None:
        with self._lock:
            ids = list(self._sessions.keys())
        for iid in ids:
            self._stop_instance(iid)

    def stop(self) -> None:
        with self._lock:
            self._closed = True
        self._stop_all_instances()
        self._coordinator.release_monitor(self.PREFIX)

    def _refresh_cached(self, *, scan_bluetooth: bool = False, force: bool = False) -> tuple[list[dict[str, str]], list[dict[str, Any]], dict[str, Any]]:
        now = time.monotonic()
        with self._lock:
            if not force and not scan_bluetooth and now < self._next_refresh:
                return list(self._options), list(self._devices), dict(self._last_diag)
        options, devices, diag = self._coordinator.list_role_devices("speaker", scan_bluetooth=scan_bluetooth)
        help_text = _format_detect_help("扬声器", diag, scanned_bt=scan_bluetooth)
        with self._lock:
            self._options = options
            self._devices = devices
            self._last_diag = diag
            self._help_text = help_text
            self._next_refresh = time.monotonic() + LIST_CACHE_TTL_S
        return options, devices, diag

    def get_tool(self) -> dict[str, Any]:
        with self._lock:
            options = list(self._options) or [{"const": "", "title": "未检测到可用扬声器（接入 USB 或开启蓝牙配对后自动刷新）"}]
            help_text = self._help_text
        actions = {
            "start": (["input_topic"], "启动外接扬声器并订阅上游 audio/pcm-16k 音频流"),
            "stop": ([], "停止外接扬声器播放并释放设备"),
            "info": ([], "查询扬声器运行状态、当前流音量与可用设备"),
            "get_volume": ([], "查询当前实例流音量 (0-100)"),
            "set_volume": (["volume"], "设置当前实例流音量 (0-100，仅缩放本卡音频流)"),
        }
        schema = action_schema(
            actions,
            {
                "input_topic": {"type": "string", "description": "上游 audio/pcm-16k ROS2 topic"},
                "volume": {"type": "integer", "minimum": 0, "maximum": 100, "description": "流音量百分比 (0-100)"},
            },
        )
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": True,
            "description": "Jetson Orin 外接扬声器（USB / 蓝牙），按实例接收标准 16kHz 单声道 PCM 音频流（audio/pcm-16k）并播放。",
            "inputSchema": schema,
            "configSchema": {
                "type": "object",
                "properties": {
                    "device_index": {
                        "type": "string",
                        "title": "扬声器设备（USB / 蓝牙）",
                        "scope": "instance",
                        "oneOf": options,
                        "description": help_text,
                        "x-options-action": "detect",
                    },
                    "volume": {
                        "type": "integer",
                        "title": "默认流音量 (0-100)",
                        "scope": "instance",
                        "minimum": 0,
                        "maximum": 100,
                        "default": 100,
                        "description": "软件流级增益，不影响宿主机系统音量。",
                    },
                },
            },
            "topic_in": [{"format": PCM_FORMAT, "desc": "输入 16kHz 单声道 PCM 音频流"}],
            "topic_out": [],
        }

    def _status(self, instance_id: str) -> dict[str, Any]:
        with self._lock:
            sess = self._sessions.get(instance_id)
            cfg = dict(self._instance_cfg.get(instance_id, {}))
            devices = list(self._devices)
            diag = dict(self._last_diag)

        state = "idle"
        if sess is not None:
            if sess.error:
                state = "error"
            elif sess.thread is not None and sess.thread.is_alive():
                state = "stopping" if sess.cancel.is_set() else ("running" if sess.started else "starting")

        volume = sess.volume if sess is not None else int(cfg.get("volume", 100))
        result: dict[str, Any] = {
            "state": state,
            "device_index": cfg.get("device_index", sess.device_id if sess else ""),
            "volume": volume,
            "volume_scope": "stream",
            "topic_in": [{"format": PCM_FORMAT, "desc": "输入 16kHz 单声道 PCM 音频流"}],
            "topic_out": [],
            "available_devices": devices,
        }
        if sess is not None:
            result["input_topic"] = sess.input_topic
            result["frames"] = sess.frames
            result["dropped"] = sess.dropped
            result["bytes_written"] = sess.bytes_written
            result["queued_chunks"] = sess.pcm_queue.qsize()
            result["last_frame_age_ms"] = (
                int((time.monotonic() - sess.last_frame) * 1000) if sess.last_frame is not None else None
            )
            if sess.endpoint is not None:
                result["pulse_device"] = sess.endpoint.pulse_name
                result["device_name"] = sess.endpoint.display_name
                result["transport"] = sess.endpoint.transport
            if sess.error:
                result["error"] = sess.error
        if diag.get("bluetooth_host"):
            result["bluetooth_host"] = diag["bluetooth_host"]
        return result

    def _spawn_paplay(self, endpoint: PulseEndpoint) -> subprocess.Popen:
        env = self._coordinator.pulse.subprocess_env()
        user_kwargs = self._coordinator.pulse.subprocess_user_kwargs()
        cmd = [
            "paplay",
            "--raw",
            "--format=s16le",
            "--rate=16000",
            "--channels=1",
            "--latency-msec=80",
            "--process-time-msec=40",
            f"--device={endpoint.pulse_name}",
        ]
        proc = subprocess.Popen(
            cmd,
            env=env,
            bufsize=0,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            **user_kwargs,
        )
        time.sleep(0.08)
        if proc.poll() is not None:
            raise RuntimeError(f"paplay 启动后立即退出 (code={proc.returncode}, device={endpoint.pulse_name})")
        return proc

    @staticmethod
    def _close_process(proc: Any) -> None:
        if proc is None:
            return
        try:
            if getattr(proc, "stdin", None) is not None:
                proc.stdin.close()
        except Exception:
            pass
        try:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=1.0)
        except Exception:
            pass

    def _request_rebind(self, sess: _SpeakerSession, new_sink: PulseEndpoint) -> None:
        """Called by AudioCoordinator when a shared Bluetooth card switches A2DP -> HFP.

        Never closes ``proc.stdin`` from the caller's thread (the playback loop owns
        stdin I/O and closing it cross-thread triggers ``ValueError``). Instead,
        records ``pending_rebind_sink`` and terminates the child so the playback
        loop cleanly tears down the old pipe and spawns a new ``paplay``.
        """
        with sess.rebind_lock:
            sess.pending_rebind_sink = new_sink
            old_proc = sess.process
        if old_proc is not None:
            try:
                if old_proc.poll() is None:
                    old_proc.terminate()
            except Exception:
                pass

    def _playback_loop(self, sess: _SpeakerSession) -> None:
        try:
            endpoint = self._coordinator.acquire_speaker(
                sess.device_id,
                sess.instance_id,
                rebind_cb=lambda new_sink: self._request_rebind(sess, new_sink),
            )
            sess.acquired = True
            sess.endpoint = endpoint
            if sess.cancel.is_set():
                return
            proc = (
                self._player_factory(endpoint, sess)
                if self._player_factory is not None
                else self._spawn_paplay(endpoint)
            )
            with sess.rebind_lock:
                sess.process = proc
            node, sub = self._create_ros_subscription(sess)
            sess.ros_node = node
            sess.ros_sub = sub
            sess.started = True
            sess.ready.set()

            deadline = time.monotonic()
            while not sess.cancel.is_set():
                # Apply any pending Bluetooth profile-switch rebind.
                with sess.rebind_lock:
                    rebind_sink = sess.pending_rebind_sink
                    sess.pending_rebind_sink = None
                    old_proc = sess.process if rebind_sink is not None else None
                    if rebind_sink is not None:
                        sess.process = None
                if rebind_sink is not None:
                    if old_proc is not None:
                        self._close_process(old_proc)
                    log.info(
                        "[ext_speaker:%s] rebinding playback sink -> %s",
                        sess.instance_id,
                        rebind_sink.pulse_name,
                    )
                    sess.endpoint = rebind_sink
                    new_proc = (
                        self._player_factory(rebind_sink, sess)
                        if self._player_factory is not None
                        else self._spawn_paplay(rebind_sink)
                    )
                    with sess.rebind_lock:
                        sess.process = new_proc

                try:
                    raw = sess.pcm_queue.get(timeout=0.1)
                except queue.Empty:
                    with sess.rebind_lock:
                        proc = sess.process
                        has_pending_rebind = sess.pending_rebind_sink is not None
                    if proc is not None and proc.poll() is not None and not has_pending_rebind and not sess.cancel.is_set():
                        raise RuntimeError(f"扬声器播放进程意外退出 (code={proc.poll()})")
                    continue

                if sess.cancel.is_set():
                    break
                scaled = scale_pcm_s16le(raw, sess.volume)
                with sess.rebind_lock:
                    proc = sess.process
                    if sess.pending_rebind_sink is not None:
                        proc = None
                if proc is None:
                    try:
                        sess.pcm_queue.put_nowait(raw)
                    except queue.Full:
                        pass
                    continue
                try:
                    remaining = memoryview(scaled)
                    while remaining and not sess.cancel.is_set():
                        written = proc.stdin.write(remaining)
                        if not written:
                            raise BrokenPipeError("paplay stdin closed")
                        remaining = remaining[written:]
                    proc.stdin.flush()
                    sess.bytes_written += len(scaled)
                    deadline = max(deadline, time.monotonic()) + len(scaled) / 32000.0
                    pace = deadline - time.monotonic() - 0.08
                    if pace > 0:
                        sess.cancel.wait(pace)
                except (BrokenPipeError, OSError, ValueError) as exc:
                    with sess.rebind_lock:
                        rebind_pending = sess.pending_rebind_sink is not None
                    if rebind_pending:
                        continue
                    if not sess.cancel.is_set():
                        raise RuntimeError(f"扬声器音频写入失败: {exc}") from exc
        except Exception as exc:
            if not sess.cancel.is_set() and not sess.error:
                sess.error = str(exc)
                log.warning("[ext_speaker:%s] playback failed: %s", sess.instance_id, exc)
        finally:
            self._destroy_ros_subscription(sess)
            with sess.rebind_lock:
                proc = sess.process
                sess.process = None
            self._close_process(proc)
            if sess.acquired:
                sess.acquired = False
                self._coordinator.release_speaker(sess.device_id, sess.instance_id)
            sess.ready.set()

    def _on_audio_chunk(self, sess: _SpeakerSession, msg: Any) -> None:
        if sess.cancel.is_set() or sess.error:
            return
        if getattr(msg, "format", "") != PCM_FORMAT:
            return
        raw = bytes(getattr(msg, "data", b""))
        if not raw or raw in EOF_MARKERS or (len(raw) % 2 != 0):
            return
        sess.frames += 1
        sess.last_frame = time.monotonic()
        for offset in range(0, len(raw), 4096):
            block = raw[offset : offset + 4096]
            try:
                sess.pcm_queue.put_nowait(block)
            except queue.Full:
                # Drop oldest chunk so live speech stays fresh instead of deadlocking.
                try:
                    sess.pcm_queue.get_nowait()
                    sess.dropped += 1
                    sess.pcm_queue.put_nowait(block)
                except queue.Empty:
                    pass

    def _create_ros_subscription(self, sess: _SpeakerSession) -> tuple[Any, Any]:
        if self._subscriber_factory is not None:
            return self._subscriber_factory(
                self._ros,
                sess.instance_id,
                sess.input_topic,
                lambda msg: self._on_audio_chunk(sess, msg),
            )
        from audio_msgs.msg import AudioChunk
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        node_name = re.sub(r"[^a-zA-Z0-9_]", "_", f"jetson_ext_spk_{sess.instance_id}")[:64]
        node = Node(node_name, context=_ros_core_context(self._ros))
        qos = QoSProfile(
            depth=20,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        sub = node.create_subscription(
            AudioChunk,
            sess.input_topic,
            lambda msg: self._on_audio_chunk(sess, msg),
            qos,
        )
        _ros_core_executor(self._ros).add_node(node)
        return node, sub

    def _destroy_ros_subscription(self, sess: _SpeakerSession) -> None:
        node = sess.ros_node
        sess.ros_node = None
        sess.ros_sub = None
        if node is None:
            return
        if self._subscriber_factory is not None:
            close = getattr(node, "close", None) or getattr(node, "destroy_node", None)
            if callable(close):
                close()
            return
        try:
            _ros_core_executor(self._ros).remove_node(node)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass

    def _stop_instance(self, instance_id: str) -> None:
        with self._lock:
            sess = self._sessions.pop(instance_id, None)
        if sess is None:
            return
        sess.cancel.set()
        with sess.rebind_lock:
            proc = sess.process
        if proc is not None:
            try:
                if proc.poll() is None:
                    proc.terminate()
            except Exception:
                pass
        if sess.thread is not None:
            sess.thread.join(timeout=4.0)
        self._destroy_ros_subscription(sess)
        if sess.acquired:
            sess.acquired = False
            self._coordinator.release_speaker(sess.device_id, sess.instance_id)

    def _handle_detect(self, args: dict[str, Any]) -> dict[str, Any]:
        instance_id = str(args.get("instance_id") or "").strip()
        with self._lock:
            saved = dict(self._instance_cfg.get(instance_id, {}))
        selected = str(args.get("device_index", saved.get("device_index", "")) or "").strip()
        options, _, diag = self._refresh_cached(scan_bluetooth=True, force=True)
        final_options = _preserve_selected_option(
            options, selected, empty_title="未检测到可用扬声器（请接入 USB 或开启蓝牙后重试）"
        )
        help_text = _format_detect_help("扬声器", diag, scanned_bt=True)
        return {
            "options": {"device_index": final_options},
            "help": {"device_index": help_text},
        }

    def _handle_config(self, args: dict[str, Any]) -> dict[str, Any]:
        instance_id = _validate_instance_id(args.get("instance_id"), allow_empty_default=True)
        if "volume" in args and args["volume"] is not None:
            vol = validate_volume(args["volume"])
        else:
            vol = None

        with self._lock:
            previous = dict(self._instance_cfg.get(instance_id, {}))
            updated = dict(previous)
            if "device_index" in args:
                updated["device_index"] = str(args.get("device_index") or "").strip()
            if vol is not None:
                updated["volume"] = vol
                if instance_id in self._sessions:
                    self._sessions[instance_id].volume = vol
            self._instance_cfg[instance_id] = updated

        new_device = updated.get("device_index", "")
        device_changed = new_device != previous.get("device_index", "")
        result: dict[str, Any] = {"status": "ok", "adapter_ok": True}
        if new_device and device_changed:
            transport, _ = parse_device_id(new_device)
            if transport == "bluetooth":
                try:
                    bt_info = self._coordinator.trigger_bluetooth_pair_async(new_device)
                    if bt_info:
                        result["bluetooth"] = bt_info
                except Exception as exc:
                    result["status"] = "error"
                    result["error"] = str(exc)
                    result["adapter_ok"] = True
        return result

    def _resolve_volume_target(self, raw_instance_id: Any) -> str:
        """Resolve which speaker instance a volume call targets.

        Agent Core's canvas execute button and single-speaker LLM calls omit
        ``instance_id``; when omitted and exactly one speaker instance is running
        (or configured), target that instance. When multiple instances are active,
        require an explicit ``instance_id`` instead of silently broadcasting to all.
        """
        explicit = str(raw_instance_id or "").strip()
        if explicit:
            return _validate_instance_id(explicit)
        with self._lock:
            active = list(self._sessions.keys())
            configured = list(self._instance_cfg.keys())
        if len(active) == 1:
            return active[0]
        if len(active) > 1:
            raise ValueError(f"当前有多个运行中的扬声器实例 ({', '.join(sorted(active))})，请指定 instance_id")
        if len(configured) == 1:
            return configured[0]
        if len(configured) > 1:
            raise ValueError(f"当前配置了多个扬声器实例 ({', '.join(sorted(configured))})，请指定 instance_id")
        return "default"

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if action == "detect":
            return self._handle_detect(args)
        if action == "config":
            return self._handle_config(args)

        if action == "info":
            raw_iid = str(args.get("instance_id") or "").strip()
            if not raw_iid:
                self._refresh_cached(scan_bluetooth=False)
                with self._lock:
                    fallback = next(iter(self._sessions), next(iter(self._instance_cfg), "default"))
                return self._status(fallback)
            return self._status(raw_iid)

        if action == "get_volume":
            target = self._resolve_volume_target(args.get("instance_id"))
            return self._status(target)

        if action == "set_volume":
            vol = validate_volume(args.get("volume"))
            target = self._resolve_volume_target(args.get("instance_id"))
            with self._lock:
                self._instance_cfg.setdefault(target, {})["volume"] = vol
                if target in self._sessions:
                    self._sessions[target].volume = vol
            return self._status(target)

        if action == "stop":
            instance_id = str(args.get("instance_id") or "").strip()
            if instance_id:
                self._stop_instance(instance_id)
                return self._status(instance_id)
            self._stop_all_instances()
            return {"state": "idle", "topic_in": [{"format": PCM_FORMAT}], "topic_out": []}

        if action == "start":
            instance_id = _validate_instance_id(args.get("instance_id"), allow_empty_default=True)
            input_topic = str(args.get("input_topic") or "").strip()
            if not input_topic:
                status = self._status(instance_id)
                status["state"] = "waiting_for_input"
                return status

            with self._lock:
                if self._closed:
                    return {"state": "error", "error": "驱动正在停止"}
                saved = dict(self._instance_cfg.get(instance_id, {}))
                device_id = str(args.get("device_index") or saved.get("device_index") or "").strip()
                volume = validate_volume(args.get("volume", saved.get("volume", 100)))

            if not device_id:
                options, _, _ = self._refresh_cached(scan_bluetooth=False, force=True)
                if options:
                    device_id = options[0]["const"]
                else:
                    return {"state": "error", "error": "未配置扬声器设备且未检测到可用外接扬声器"}

            self._stop_instance(instance_id)
            sess = _SpeakerSession(
                instance_id=instance_id,
                device_id=device_id,
                input_topic=input_topic,
                volume=volume,
            )
            sess.thread = threading.Thread(
                target=self._playback_loop,
                args=(sess,),
                name=f"ext-speaker-{instance_id}",
                daemon=True,
            )
            with self._lock:
                self._instance_cfg.setdefault(instance_id, {}).update(
                    {"device_index": device_id, "volume": volume}
                )
                self._sessions[instance_id] = sess
            sess.thread.start()

            sess.ready.wait(timeout=START_READY_WAIT_S)
            status = self._status(instance_id)
            if status["state"] == "error":
                self._stop_instance(instance_id)
            elif status["state"] in ("starting", "running"):
                status["readiness"] = status["state"]
                status["state"] = "running"
            return status

        return None
