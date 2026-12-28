"""remote_screen: cast text, images, videos, live ROS 2 streams, and web URLs to a paired PC monitor.

    agent / canvas ── remote_screen ──HTTP/SSE──> PC standby agent ──> isolated fullscreen browser

Design invariants:
* Pure data-casting card (no games, no QR codes, no separate setup webpage).
* Pairing (configSchema `x-options-action: "pair"`) works like a TV code: the PC generates
  and displays a code, the operator types it into the card settings, and only the screen
  that registered with that code is paired and may be connected. When no PC is online the
  same button shows install commands that carry the agent's SHA-256.
* Lazy `rclpy` initialization inside `RosStreamRelay` so deployments and tests without
  ROS 2 installed work cleanly.
* `dispatch()` always returns a plain `dict` (never pre-wrapped MCP content blocks).
"""

from __future__ import annotations

import collections
import hashlib
import hmac
import json
import mimetypes
import os
import pathlib
import queue
import re
import secrets
import socket
import tempfile
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Callable
from urllib.parse import urlencode, urlparse

from common.vendor_runtime import action_schema, tool

# ── Constants ──────────────────────────────────────────────────────────────────

AGENT_STALE_S = 45.0
AGENT_POLL_DEFAULT_S = 25.0
CONNECT_WAIT_DEFAULT_S = 8.0
MAX_MEDIA_ITEMS = 20
MAX_IMAGE_BYTES = 15 * 1024 * 1024  # 15 MB
MAX_VIDEO_BYTES = 150 * 1024 * 1024  # 150 MB
ALLOWED_LOCAL_MEDIA_ROOTS = ("/work/uploads", "/work", "/tmp")
ALLOWED_IMAGE_EXTS = frozenset({".png", ".jpg", ".jpeg", ".webp", ".gif", ".bmp", ".svg"})
ALLOWED_VIDEO_EXTS = frozenset({".mp4", ".webm", ".mov", ".m4v", ".ogv", ".ogg"})
ALLOWED_MEDIA_EXTS = ALLOWED_IMAGE_EXTS | ALLOWED_VIDEO_EXTS
DEFAULT_PAIRED_PATH = "/opt/phanthy-motus/data/remote_screen/paired.json"
STREAM_JSON_MIN_INTERVAL_S = 0.1  # ~10 Hz throttle for data/json SSE updates

_SCREEN_ID_RE = re.compile(r"[^A-Za-z0-9._-]")
_NOT_PAIRED_HELP = (
    "还没配对电脑屏幕：点击右侧按钮查看安装命令；在目标电脑运行后，把它显示的配对码填到「配对码」，再点一次。"
)
_SCREEN_DIR = pathlib.Path(__file__).resolve().parent / "screen"
MIN_PAIR_CODE_CHARS = 8


def pair_code_digest(code: Any) -> str:
    """SHA-256 of a normalized pair code; "" when it is too short to authenticate a screen."""
    normalized = re.sub(r"[^A-Z0-9]", "", str(code or "")[:64].upper())
    if len(normalized) < MIN_PAIR_CODE_CHARS:
        return ""
    return hashlib.sha256(normalized.encode("ascii")).hexdigest()


def install_help(port: int) -> str:
    """Install commands for the canvas settings dialog.

    The agent itself is downloaded over plain HTTP, so its checksum must not travel
    with it: it reaches the operator through Agent Core's settings dialog, and the
    server address is this robot's own rather than a request's Host header.
    """
    server = f"http://{_detect_lan_ip()}:{port}"
    ps1 = hashlib.sha256((_SCREEN_DIR / "screen_agent.ps1").read_bytes()).hexdigest()
    py = hashlib.sha256((_SCREEN_DIR / "screen_agent.py").read_bytes()).hexdigest()
    return (
        "请在目标电脑运行下面的命令，再把窗口里显示的配对码填到「配对码」，然后点右侧按钮。\n"
        "Windows（PowerShell）：\n"
        f'$f="$env:TEMP\\motus_screen_agent.ps1"; iwr -UseBasicParsing {server}/screen/agent.ps1 -OutFile $f; '
        f"if((Get-FileHash $f -Algorithm SHA256).Hash -eq '{ps1}')"
        f"{{powershell -NoProfile -ExecutionPolicy Bypass -File $f -Server {server}}}"
        "else{del $f; '校验失败，已删除'}\n"
        "macOS / Linux：\n"
        f'f="$(mktemp)" && curl -fsSL {server}/screen/agent.py -o "$f" && '
        f"python3 -c 'import hashlib,sys; sys.exit(hashlib.sha256(open(sys.argv[1],\"rb\").read()).hexdigest()!=\"{py}\")' \"$f\" && "
        f'python3 "$f" --server {server}'
    )


_MEDIA_MIME_FALLBACKS = {
    ".png": "image/png",
    ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg",
    ".webp": "image/webp",
    ".gif": "image/gif",
    ".bmp": "image/bmp",
    ".svg": "image/svg+xml",
    ".mp4": "video/mp4",
    ".m4v": "video/mp4",
    ".webm": "video/webm",
    ".mov": "video/quicktime",
    ".ogv": "video/ogg",
    ".ogg": "video/ogg",
}


# ── Helpers ────────────────────────────────────────────────────────────────────

def normalize_screen_id(raw: str) -> str:
    s = (raw or "").strip()
    return _SCREEN_ID_RE.sub("-", s).strip("-")[:48]


def _clean_text(raw: Any, max_len: int) -> str:
    if raw is None:
        return ""
    text = str(raw).strip()
    return text[:max_len] if len(text) > max_len else text


def _is_safe_http_url(url: str) -> bool:
    u = (url or "").strip()
    return u.startswith("http://") or u.startswith("https://")


def _looks_like_local_path(val: str) -> bool:
    if not val:
        return False
    if val.startswith("/"):
        return True
    if os.name == "nt" and len(val) >= 3 and val[0].isalpha() and val[1] == ":" and val[2] in ("\\", "/"):
        return True
    return False


def _detect_lan_ip() -> str:
    """Best-effort non-loopback LAN IP detection without sending any packets."""
    for target in (("10.255.255.255", 80), ("192.0.2.1", 80)):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.connect(target)
            ip = sock.getsockname()[0]
            if ip and not ip.startswith("127.") and ip != "0.0.0.0":
                return ip
        except OSError:
            continue
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
    return "<机器人IP>"


def _allowed_roots() -> list[pathlib.Path]:
    roots: list[pathlib.Path] = []
    for raw in ALLOWED_LOCAL_MEDIA_ROOTS:
        try:
            roots.append(pathlib.Path(raw).resolve())
        except OSError:
            pass
    # Include configured file_intake upload dir (tests may override FILE_INTAKE_DIR)
    env_intake = os.environ.get("FILE_INTAKE_DIR", "").strip()
    if env_intake:
        try:
            roots.append(pathlib.Path(env_intake).resolve())
        except OSError:
            pass
    if os.name == "nt":
        try:
            roots.append(pathlib.Path(tempfile.gettempdir()).resolve())
        except OSError:
            pass
    return roots


def validate_local_media(
    path_str: str,
    allowed_exts: frozenset[str],
    max_bytes: int,
) -> tuple[pathlib.Path | None, str]:
    raw = (path_str or "").strip()
    if not raw:
        return None, "media path is empty"
    try:
        resolved = pathlib.Path(raw).resolve(strict=True)
    except OSError:
        return None, f"media file not found: {raw}"
    if not resolved.is_file():
        return None, f"media path is not a file: {raw}"

    under_root = False
    for root in _allowed_roots():
        try:
            resolved.relative_to(root)
            under_root = True
            break
        except ValueError:
            continue
    if not under_root:
        return None, "media file must be inside /work/uploads, /work, or /tmp"

    ext = resolved.suffix.lower()
    if ext not in allowed_exts:
        return None, f"unsupported file extension: {ext or '(none)'}"

    try:
        size = resolved.stat().st_size
    except OSError as exc:
        return None, f"cannot stat media file: {exc}"
    if size <= 0 or size > max_bytes:
        return None, f"file size must be between 1 byte and {max_bytes} bytes"

    return resolved, ""


def _guess_mime(path: pathlib.Path) -> str:
    ext = path.suffix.lower()
    return mimetypes.guess_type(str(path))[0] or _MEDIA_MIME_FALLBACKS.get(ext, "application/octet-stream")


def _infer_stream_format_from_topic(topic: str) -> str:
    low = (topic or "").lower()
    if any(k in low for k in ("image", "camera", "cam", "rgb", "video", "frame", "jpeg", "mjpeg")):
        return "image/jpeg"
    if any(k in low for k in ("json", "decision", "text", "result", "status", "event", "asr", "ocr", "detect", "message")):
        return "data/json"
    return "image/jpeg"


def _stopped_error() -> dict[str, Any]:
    return {
        "ok": False,
        "error": "screen_stopped",
        "message": "remote_screen 卡片当前已停止，请先启动卡片（start）后再连接或投屏",
    }


# ── Lazy ROS 2 Live Stream Relay ──────────────────────────────────────────────

class RosStreamRelay:
    """Lazily subscribes to a wired ROS 2 topic (`image/jpeg` or `data/json`).

    Never imports `rclpy` until `subscribe()` is called, so tests and
    `visitor_badge`-only deployments without ROS 2 stay unaffected.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._frame_cond = threading.Condition(self._lock)
        self._topic: str = ""
        self._format: str = ""
        self._latest_jpeg: bytes | None = None
        self._frame_seq: int = 0
        self._active_gen: int = 0
        self._last_json_push: float = 0.0
        self._on_json: Callable[[str, Any], None] | None = None

        self._ros_active: bool = False
        self._stop_event: threading.Event | None = None
        self._spin_thread: threading.Thread | None = None
        self._ctx: Any = None
        self._node: Any = None
        self._executor: Any = None

    def set_json_callback(self, cb: Callable[[str, Any], None] | None) -> None:
        with self._lock:
            self._on_json = cb

    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "topic": self._topic or None,
                "format": self._format or None,
                "frame_seq": self._frame_seq,
                "ros_active": self._ros_active,
            }

    def push_jpeg_frame(self, data: bytes) -> None:
        """Record a new JPEG frame and wake all waiting MJPEG streams."""
        if not data:
            return
        with self._lock:
            self._latest_jpeg = bytes(data)
            self._frame_seq += 1
            self._frame_cond.notify_all()

    def push_json_message(self, raw: Any, *, force: bool = False) -> bool:
        """Throttle (~10 Hz) and forward a `data/json` payload to SSE listeners."""
        now = time.monotonic()
        with self._lock:
            if not force and self._last_json_push > 0 and (now - self._last_json_push) < STREAM_JSON_MIN_INTERVAL_S:
                return False
            self._last_json_push = now
            topic = self._topic
            cb = self._on_json
        if cb is None:
            return False
        payload = raw
        if isinstance(raw, str):
            try:
                payload = json.loads(raw)
            except (ValueError, TypeError):
                payload = raw
        try:
            cb(topic, payload)
        except Exception:
            pass
        return True

    def wait_next_jpeg(self, last_seq: int, timeout_s: float = 1.0) -> tuple[int, bytes | None]:
        """Block until a newer JPEG frame arrives or `timeout_s` elapses."""
        with self._frame_cond:
            if self._frame_seq == last_seq:
                self._frame_cond.wait(timeout=max(0.05, float(timeout_s)))
            if self._frame_seq != last_seq and self._latest_jpeg is not None:
                return self._frame_seq, self._latest_jpeg
            return self._frame_seq, None

    def subscribe(self, topic: str, fmt: str = "") -> dict[str, Any]:
        """Switch active stream subscription to `topic` (tearing down previous node)."""
        clean_topic = (topic or "").strip()
        if not clean_topic:
            return {"ok": False, "error": "topic_required", "message": "缺少 input_topic"}

        self.unsubscribe()

        chosen_fmt = (fmt or "").strip()
        ros_active = False
        ros_err = ""

        # Attempt lazy rclpy subscription
        try:
            import rclpy
            import rclpy.executors
            from rclpy.context import Context
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

            domain_id = int(os.environ.get("ROS_DOMAIN_ID", "42"))
            ctx = Context()
            rclpy.init(context=ctx, domain_id=domain_id)
            node = Node(f"remote_screen_relay_{uuid.uuid4().hex[:6]}", context=ctx)

            # Auto-detect format from ROS graph if not explicitly specified
            if not chosen_fmt:
                try:
                    for t_name, t_types in node.get_topic_names_and_types():
                        if t_name == clean_topic:
                            joined = " ".join(t_types)
                            if "CompressedImage" in joined:
                                chosen_fmt = "image/jpeg"
                            elif "String" in joined:
                                chosen_fmt = "data/json"
                            break
                except Exception:
                    pass
            if not chosen_fmt:
                chosen_fmt = _infer_stream_format_from_topic(clean_topic)

            if chosen_fmt == "data/json":
                from std_msgs.msg import String as RosString

                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    durability=DurabilityPolicy.VOLATILE,
                )
                node.create_subscription(
                    RosString,
                    clean_topic,
                    lambda msg: self.push_json_message(getattr(msg, "data", "")),
                    qos,
                )
            else:
                from sensor_msgs.msg import CompressedImage

                chosen_fmt = "image/jpeg"
                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=2,
                    durability=DurabilityPolicy.VOLATILE,
                )
                node.create_subscription(
                    CompressedImage,
                    clean_topic,
                    lambda msg: self.push_jpeg_frame(bytes(getattr(msg, "data", b""))),
                    qos,
                )

            executor = rclpy.executors.SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            stop_ev = threading.Event()

            def _spin() -> None:
                try:
                    while not stop_ev.is_set() and rclpy.ok(context=ctx):
                        executor.spin_once(timeout_sec=0.1)
                except Exception as exc:
                    print(f"[remote_screen] ros relay spin stopped: {type(exc).__name__}", flush=True)

            thread = threading.Thread(target=_spin, name="remote_screen_ros", daemon=True)
            with self._lock:
                self._topic = clean_topic
                self._format = chosen_fmt
                self._latest_jpeg = None
                self._frame_seq = 0
                self._last_json_push = 0.0
                self._active_gen += 1
                self._ctx = ctx
                self._node = node
                self._executor = executor
                self._stop_event = stop_ev
                self._spin_thread = thread
                self._ros_active = True
                self._frame_cond.notify_all()
            thread.start()
            ros_active = True
        except ImportError:
            if not chosen_fmt:
                chosen_fmt = _infer_stream_format_from_topic(clean_topic)
            with self._lock:
                self._topic = clean_topic
                self._format = chosen_fmt
                self._latest_jpeg = None
                self._frame_seq = 0
                self._last_json_push = 0.0
                self._active_gen += 1
                self._ros_active = False
                self._frame_cond.notify_all()
        except Exception as exc:
            ros_err = f"{type(exc).__name__}: {str(exc)[:120]}"
            if not chosen_fmt:
                chosen_fmt = _infer_stream_format_from_topic(clean_topic)
            with self._lock:
                self._topic = clean_topic
                self._format = chosen_fmt
                self._latest_jpeg = None
                self._frame_seq = 0
                self._last_json_push = 0.0
                self._active_gen += 1
                self._ros_active = False
                self._frame_cond.notify_all()

        res: dict[str, Any] = {
            "ok": True,
            "topic": clean_topic,
            "format": chosen_fmt,
            "ros_active": ros_active,
        }
        if ros_err:
            res["warning"] = ros_err
        return res

    def unsubscribe(self) -> None:
        with self._lock:
            stop_ev = self._stop_event
            thread = self._spin_thread
            executor = self._executor
            node = self._node
            ctx = self._ctx
            self._stop_event = None
            self._spin_thread = None
            self._executor = None
            self._node = None
            self._ctx = None
            self._ros_active = False
            self._topic = ""
            self._format = ""
            self._latest_jpeg = None
            self._active_gen += 1
            self._frame_cond.notify_all()

        if stop_ev is not None:
            stop_ev.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if ctx is not None:
            try:
                import rclpy
                if rclpy.ok(context=ctx):
                    rclpy.shutdown(context=ctx)
            except Exception:
                pass


# ── Screen state & hub ────────────────────────────────────────────────────────

@dataclass
class ScreenEntry:
    screen_id: str
    name: str
    state: str = "standby"  # "standby" | "connecting" | "connected"
    agent_token: str = ""
    display_token: str = ""
    code_sha256: str = ""
    agent_connected: bool = False
    agent_last_seen: float = 0.0
    platform: str = ""
    browser: str = ""
    last_error: str = ""
    paired: bool = False
    created_at: float = field(default_factory=time.time)
    connected_at: float = 0.0
    agent_cmd_queue: "queue.Queue[dict[str, Any]]" = field(default_factory=queue.Queue)
    sse_clients: "list[queue.Queue[dict[str, Any]]]" = field(default_factory=list)
    viewer_ready: threading.Event = field(default_factory=threading.Event)
    current_scene: dict[str, Any] | None = None

    def is_alive(self, now: float | None = None) -> bool:
        now = time.time() if now is None else now
        if self.sse_clients:
            return True
        if self.agent_connected:
            return (now - self.agent_last_seen) <= AGENT_STALE_S
        return False

    def public_dict(self) -> dict[str, Any]:
        return {
            "screen_id": self.screen_id,
            "name": self.name,
            "state": self.state,
            "paired": self.paired,
            "viewer_online": len(self.sse_clients) > 0,
            "agent_online": self.agent_connected,
            "platform": self.platform or None,
            "browser": self.browser or None,
            "scene": (self.current_scene or {}).get("kind") if self.state == "connected" else None,
            "last_error": self.last_error or None,
        }


@dataclass
class MediaItem:
    media_id: str
    data: bytes | None
    content_type: str
    created_at: float
    file_path: pathlib.Path | None = None


class ScreenHub:
    """Thread-safe registry for PC standby agents, SSE viewers, paired screens, and media."""

    def __init__(self, paired_file: str = DEFAULT_PAIRED_PATH) -> None:
        self._lock = threading.Lock()
        self._screens: dict[str, ScreenEntry] = {}
        self._media: "collections.OrderedDict[str, MediaItem]" = collections.OrderedDict()
        self._paired_file = pathlib.Path(paired_file)
        self._paired_records: dict[str, dict[str, Any]] = {}
        self._selected_screen_id: str = ""
        self._started: bool = True
        self._home_scene: dict[str, Any] | None = None
        self._closed_on_request = False
        self._last_pair_help: str = ""
        self._load_paired_sync()

    # ── Pairing persistence ───────────────────────────────────────────────────

    def _load_paired_sync(self) -> None:
        try:
            if not self._paired_file.is_file():
                return
            raw = json.loads(self._paired_file.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                paired = raw.get("paired") or {}
                if isinstance(paired, dict):
                    self._paired_records = {
                        str(sid): dict(rec)
                        for sid, rec in paired.items()
                        if isinstance(rec, dict)
                    }
                self._selected_screen_id = normalize_screen_id(str(raw.get("selected_screen_id") or ""))
        except Exception:
            self._paired_records = {}

    def _save_paired_locked(self) -> None:
        payload = {
            "paired": self._paired_records,
            "selected_screen_id": self._selected_screen_id,
        }
        try:
            self._paired_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._paired_file.with_suffix(".tmp")
            tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(tmp, self._paired_file)
        except OSError:
            pass

    # ── Lifecycle & config ────────────────────────────────────────────────────

    def is_started(self) -> bool:
        with self._lock:
            return self._started

    def set_started(self, flag: bool) -> None:
        with self._lock:
            self._started = bool(flag)

    def set_selected_screen_id(self, screen_id: str) -> None:
        sid = normalize_screen_id(screen_id)
        with self._lock:
            self._selected_screen_id = sid
            self._save_paired_locked()

    def get_selected_screen_id(self) -> str:
        with self._lock:
            return self._selected_screen_id

    # ── Home scene (avatar_screen) ────────────────────────────────────────────

    def _home_scene_for(self, entry: ScreenEntry) -> dict[str, Any]:
        if self._home_scene is not None:
            return self._home_scene
        return {"kind": "ready", "title": f"已连接到 {entry.name}", "ts": time.time()}

    def set_home_scene(self, scene: dict[str, Any] | None, *, redraw: bool = True) -> None:
        """What a connected screen shows while nothing is cast onto it; None is the plain ready page."""
        with self._lock:
            old, self._home_scene = self._home_scene, scene
            home_kinds = {"ready", (old or {}).get("kind")}
            at_home = [
                e for e in self._screens.values()
                if (e.current_scene or {}).get("kind") in home_kinds
            ]
            scenes = [(e, self._home_scene_for(e)) for e in at_home]
            if not redraw:
                for entry, home in scenes:
                    entry.current_scene = home
        if redraw:
            for entry, home in scenes:
                self._push_scene(entry, home)

    def broadcast_avatar(self, event: dict[str, Any]) -> int:
        """Send a conversation event to every screen that is showing the avatar right now."""
        with self._lock:
            clients = [
                q for e in self._screens.values()
                if e.state == "connected" and (e.current_scene or {}).get("kind") == "avatar"
                for q in e.sse_clients
            ]
        return self._push_to_queues(clients, {"type": "avatar", **event})

    def closed_on_request(self) -> bool:
        """True after `disconnect`, until something connects again."""
        with self._lock:
            return self._closed_on_request

    # ── Token verification ────────────────────────────────────────────────────

    def verify_agent_token(self, screen_id: str, token: str) -> ScreenEntry | None:
        sid = normalize_screen_id(screen_id)
        with self._lock:
            entry = self._screens.get(sid)
            if not entry or not entry.agent_token or not token:
                return None
            if not hmac.compare_digest(entry.agent_token, token):
                return None
            return entry

    def verify_display_token(self, screen_id: str, token: str) -> ScreenEntry | None:
        sid = normalize_screen_id(screen_id)
        with self._lock:
            entry = self._screens.get(sid)
            if not entry or not entry.display_token or not token:
                return None
            if not hmac.compare_digest(entry.display_token, token):
                return None
            return entry

    # ── Housekeeping ──────────────────────────────────────────────────────────

    def _prune_stale_locked(self) -> None:
        now = time.time()
        dead = [sid for sid, e in self._screens.items() if not e.is_alive(now)]
        for sid in dead:
            self._screens.pop(sid, None)

    def _find_screen_locked(self, identifier: str) -> tuple[ScreenEntry | None, str]:
        self._prune_stale_locked()
        raw = (identifier or "").strip()
        if not raw:
            return None, "empty"

        sid = normalize_screen_id(raw)
        if sid in self._screens:
            return self._screens[sid], ""

        lowered = raw.lower()
        matches = [e for e in self._screens.values() if e.name.lower() == lowered]
        if len(matches) == 1:
            return matches[0], ""
        if len(matches) > 1:
            return None, "ambiguous_name"
        return None, "not_found"

    # ── PC standby agent HTTP methods ─────────────────────────────────────────

    def register_pc_agent(
        self,
        *,
        name: str = "",
        screen_id: str = "",
        code: str = "",
        platform: str = "",
        browser: str = "",
    ) -> dict[str, Any]:
        digest = pair_code_digest(code)
        if not digest:
            return {
                "ok": False,
                "error": "invalid_pair_code",
                "message": f"待机脚本必须提供至少 {MIN_PAIR_CODE_CHARS} 位字母或数字的配对码",
            }

        now = time.time()
        with self._lock:
            self._prune_stale_locked()
            sid = normalize_screen_id(screen_id) or f"PC-{secrets.token_hex(2).upper()}"
            clean_name = _clean_text(name, 60) or sid
            record = self._paired_records.get(sid)
            was_paired = record is not None
            entry = self._screens.get(sid)
            # A screen ID is public; only the code it was first seen with may claim it.
            owner = entry.code_sha256 if entry else str((record or {}).get("code_sha256") or "")
            if (entry or record) and not hmac.compare_digest(owner, digest):
                return {
                    "ok": False,
                    "error": "invalid_pair_code",
                    "message": f"屏幕编号 {sid} 已被另一个配对码占用；如果是本机重装，请先运行 --uninstall 再重新配对",
                }
            if entry is None:
                entry = ScreenEntry(
                    screen_id=sid,
                    name=clean_name,
                    state="standby",
                    agent_token=secrets.token_urlsafe(24),
                    display_token=secrets.token_urlsafe(24),
                    code_sha256=digest,
                    agent_connected=True,
                    agent_last_seen=now,
                    platform=_clean_text(platform, 32),
                    browser=_clean_text(browser, 32),
                    paired=was_paired,
                )
                self._screens[sid] = entry
            else:
                entry.name = clean_name
                entry.agent_connected = True
                entry.agent_last_seen = now
                entry.platform = _clean_text(platform, 32) or entry.platform
                entry.browser = _clean_text(browser, 32) or entry.browser
                entry.last_error = ""
                entry.paired = entry.paired or was_paired
                if not entry.agent_token:
                    entry.agent_token = secrets.token_urlsafe(24)
                if not entry.display_token:
                    entry.display_token = secrets.token_urlsafe(24)
                if not entry.sse_clients:
                    entry.state = "standby"

            if was_paired:
                self._paired_records[sid] = {
                    **self._paired_records[sid],
                    "screen_id": sid,
                    "name": entry.name,
                    "platform": entry.platform,
                }
                self._save_paired_locked()

            return {
                "ok": True,
                "screen_id": entry.screen_id,
                "name": entry.name,
                "agent_token": entry.agent_token,
                "state": entry.state,
            }

    def poll_pc_agent(
        self,
        screen_id: str,
        agent_token: str,
        timeout_s: float = AGENT_POLL_DEFAULT_S,
    ) -> dict[str, Any]:
        entry = self.verify_agent_token(screen_id, agent_token)
        if entry is None:
            return {"ok": False, "error": "unauthorized", "message": "无效的屏幕代理会话，请重新注册"}

        with self._lock:
            entry.agent_connected = True
            entry.agent_last_seen = time.time()
            cmd_q = entry.agent_cmd_queue

        wait = max(0.05, min(float(timeout_s), 30.0))
        try:
            cmd = cmd_q.get(timeout=wait)
            with self._lock:
                entry.agent_last_seen = time.time()
            return {"ok": True, "command": cmd}
        except queue.Empty:
            with self._lock:
                entry.agent_last_seen = time.time()
            return {"ok": True, "command": None}

    def report_pc_agent_status(
        self,
        screen_id: str,
        agent_token: str,
        *,
        status: str = "",
        error: str = "",
        browser: str = "",
    ) -> dict[str, Any]:
        entry = self.verify_agent_token(screen_id, agent_token)
        if entry is None:
            return {"ok": False, "error": "unauthorized"}

        with self._lock:
            entry.agent_last_seen = time.time()
            if browser:
                entry.browser = _clean_text(browser, 32)
            if error:
                entry.last_error = _clean_text(error, 200)
                if entry.state == "connecting":
                    entry.state = "standby"
                entry.viewer_ready.set()
            elif status == "closed":
                entry.last_error = ""
                if not entry.sse_clients:
                    entry.state = "standby"
                    entry.current_scene = None
        return {"ok": True}

    def unregister_pc_agent(self, screen_id: str, agent_token: str) -> dict[str, Any]:
        entry = self.verify_agent_token(screen_id, agent_token)
        if entry is None:
            return {"ok": False, "error": "unauthorized"}

        with self._lock:
            entry.agent_connected = False
            clients = list(entry.sse_clients)
            self._screens.pop(entry.screen_id, None)

        self._push_to_queues(clients, {"type": "disconnected", "screen_id": entry.screen_id, "autoclose": True})
        return {"ok": True}

    # ── SSE viewer lifecycle ──────────────────────────────────────────────────

    def attach_sse(self, screen_id: str, token: str) -> tuple[ScreenEntry | None, "queue.Queue[dict[str, Any]] | None", dict[str, Any] | None]:
        entry = self.verify_display_token(screen_id, token)
        if entry is None:
            return None, None, None

        q: "queue.Queue[dict[str, Any]]" = queue.Queue(maxsize=64)
        with self._lock:
            entry.sse_clients.append(q)
            if entry.state == "connecting":
                entry.state = "connected"
                entry.connected_at = time.time()
                entry.last_error = ""
            entry.viewer_ready.set()
            hello = {
                "type": "hello",
                "screen_id": entry.screen_id,
                "name": entry.name,
                "state": entry.state,
                "scene": entry.current_scene if entry.state == "connected" else None,
            }
        return entry, q, hello

    def detach_sse(self, entry: ScreenEntry, q: "queue.Queue[dict[str, Any]]") -> None:
        with self._lock:
            if q in entry.sse_clients:
                entry.sse_clients.remove(q)
            if not entry.sse_clients:
                entry.viewer_ready.clear()
                if entry.state == "connected":
                    entry.state = "standby"
                    entry.current_scene = None

    @staticmethod
    def _push_to_queues(queues: "list[queue.Queue[dict[str, Any]]]", payload: dict[str, Any]) -> int:
        sent = 0
        for q in queues:
            try:
                q.put_nowait(payload)
                sent += 1
            except queue.Full:
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    q.put_nowait(payload)
                    sent += 1
                except queue.Full:
                    pass
        return sent

    def _broadcast_entry(self, entry: ScreenEntry, payload: dict[str, Any]) -> int:
        with self._lock:
            clients = list(entry.sse_clients)
        return self._push_to_queues(clients, payload)

    def broadcast_stream_data(self, topic: str, payload: Any) -> None:
        ts = time.time()
        targets: list[tuple[str, list[queue.Queue[dict[str, Any]]]]] = []
        with self._lock:
            for entry in self._screens.values():
                scene = entry.current_scene or {}
                if (
                    entry.state == "connected"
                    and scene.get("kind") == "stream"
                    and scene.get("stream_format") == "data/json"
                    and scene.get("topic") == topic
                    and entry.sse_clients
                ):
                    targets.append((entry.screen_id, list(entry.sse_clients)))
        for sid, clients in targets:
            self._push_to_queues(
                clients,
                {
                    "type": "stream_data",
                    "screen_id": sid,
                    "topic": topic,
                    "payload": payload,
                    "ts": ts,
                },
            )

    # ── Scoped media registry ─────────────────────────────────────────────────

    def register_media_file(self, path: pathlib.Path, content_type: str) -> str:
        media_id = secrets.token_urlsafe(18)
        item = MediaItem(
            media_id=media_id,
            data=None,
            content_type=content_type,
            created_at=time.time(),
            file_path=path,
        )
        with self._lock:
            self._media[media_id] = item
            while len(self._media) > MAX_MEDIA_ITEMS:
                self._media.popitem(last=False)
        return media_id

    def register_media_bytes(self, data: bytes, content_type: str) -> str:
        media_id = secrets.token_urlsafe(18)
        item = MediaItem(
            media_id=media_id,
            data=data,
            content_type=content_type,
            created_at=time.time(),
            file_path=None,
        )
        with self._lock:
            self._media[media_id] = item
            while len(self._media) > MAX_MEDIA_ITEMS:
                self._media.popitem(last=False)
        return media_id

    def get_media(self, media_id: str) -> MediaItem | None:
        with self._lock:
            return self._media.get(media_id)

    # ── Pairing & settings choices ────────────────────────────────────────────

    def form_choices(self, saved_screen_id: str = "") -> dict[str, Any]:
        with self._lock:
            self._prune_stale_locked()
            online_map = {e.screen_id: e for e in self._screens.values()}
            records = dict(self._paired_records)
            help_text = self._last_pair_help or _NOT_PAIRED_HELP

        options: list[dict[str, str]] = []
        seen: set[str] = set()
        for sid, entry in sorted(online_map.items(), key=lambda kv: (kv[1].name.lower(), kv[0])):
            tag = "在线·已配对" if entry.paired else "在线"
            options.append({"const": sid, "title": f"{entry.name} ({sid}, {tag})"})
            seen.add(sid)
        for sid, rec in sorted(records.items()):
            if sid in seen:
                continue
            name = rec.get("name") or sid
            options.append({"const": sid, "title": f"{name} ({sid}, 离线·已配对)"})
            seen.add(sid)
        if saved_screen_id and saved_screen_id not in seen:
            options.append({"const": saved_screen_id, "title": f"{saved_screen_id}（当前设置，未在线）"})

        return {
            "options": {"screen_id": options},
            "help": {"screen_id": help_text},
        }

    def pair_screen(self, code: str, port: int = 15750, saved_screen_id: str = "") -> dict[str, Any]:
        """Pair the one online screen that is displaying `code`; nothing else is ever paired."""
        digest = pair_code_digest(code)
        with self._lock:
            self._prune_stale_locked()
            online = len(self._screens)
            matched = [
                e for e in self._screens.values()
                if digest and hmac.compare_digest(e.code_sha256, digest)
            ]
            if len(matched) == 1:
                entry = matched[0]
                entry.paired = True
                self._paired_records[entry.screen_id] = {
                    "screen_id": entry.screen_id,
                    "name": entry.name,
                    "platform": entry.platform,
                    "code_sha256": entry.code_sha256,
                    "paired_at": time.time(),
                }
                self._selected_screen_id = entry.screen_id
                self._save_paired_locked()
                help_msg = f"已配对：{entry.name}（{entry.screen_id}）。点击保存即可投屏。"
            elif matched:
                help_msg = "有多台电脑使用同一个配对码，无法确定是哪一台，没有配对。"
            elif not online:
                help_msg = "没有检测到运行待机脚本的电脑。\n" + install_help(port)
            elif not digest:
                help_msg = f"检测到 {online} 台待机电脑。请把目标电脑窗口里显示的配对码填到「配对码」，再点右侧按钮。\n还没安装的话：\n" + install_help(port)
            else:
                help_msg = f"检测到 {online} 台待机电脑，但配对码都对不上，没有配对。请核对目标电脑窗口里显示的配对码。\n还没安装的话：\n" + install_help(port)
            self._last_pair_help = help_msg
            selected = self._selected_screen_id
            paired = [e.public_dict() for e in matched] if len(matched) == 1 else []

        choices = self.form_choices(saved_screen_id=saved_screen_id or selected)
        return {
            "status": "ok",
            "paired_count": len(paired),
            "selected_screen_id": selected or None,
            "screens": paired,
            "message": help_msg,
            **choices,
        }

    # ── Card / LLM tool actions ───────────────────────────────────────────────

    def list_screens(self) -> dict[str, Any]:
        with self._lock:
            self._prune_stale_locked()
            online = [
                e.public_dict()
                for e in sorted(self._screens.values(), key=lambda s: (s.state != "connected", s.name.lower(), s.screen_id))
            ]
            paired_offline = [
                {
                    "screen_id": sid,
                    "name": rec.get("name") or sid,
                    "state": "offline",
                    "paired": True,
                    "viewer_online": False,
                    "agent_online": False,
                    "platform": rec.get("platform") or None,
                }
                for sid, rec in sorted(self._paired_records.items())
                if sid not in self._screens
            ]
            selected = self._selected_screen_id or None

        connected_count = sum(1 for s in online if s["state"] == "connected")
        return {
            "ok": True,
            "screens": online,
            "paired_offline": paired_offline,
            "selected_screen_id": selected,
            "connected_count": connected_count,
            "total_count": len(online),
        }

    def connect(
        self,
        screen_id: str = "",
        *,
        default_screen_id: str = "",
        timeout_s: float = CONNECT_WAIT_DEFAULT_S,
        cancel_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if not self._started:
                return _stopped_error()
            target_key = (screen_id or default_screen_id or self._selected_screen_id or "").strip()
            if not target_key:
                self._prune_stale_locked()
                avail = [e.public_dict() for e in self._screens.values()]
                return {
                    "ok": False,
                    "error": "screen_id_required",
                    "message": "请指定要连接的 screen_id（或在卡片设置里点击配对保存默认屏幕）",
                    "available_screens": avail,
                }

            entry, reason = self._find_screen_locked(target_key)
            if entry is None:
                avail = [e.public_dict() for e in self._screens.values()]
                msg = (
                    f'有多个同名屏幕 "{target_key}"，请改用具体的 screen_id'
                    if reason == "ambiguous_name"
                    else f'未找到在线屏幕 "{target_key}"'
                )
                return {
                    "ok": False,
                    "error": reason,
                    "message": msg,
                    "available_screens": avail,
                }

            if not entry.paired:
                return {
                    "ok": False,
                    "error": "screen_not_paired",
                    "message": f'屏幕 "{entry.name}" 还没有配对，请在卡片设置里填写它显示的配对码',
                }

            if not entry.agent_connected:
                return {
                    "ok": False,
                    "error": "agent_offline",
                    "message": f'电脑待机代理 "{entry.name}" 当前离线',
                }

            if entry.state == "connected" and entry.sse_clients:
                return {
                    "ok": True,
                    "action": "connect",
                    "screen_id": entry.screen_id,
                    "name": entry.name,
                    "state": "connected",
                    "browser_ready": True,
                    "already_connected": True,
                }

            entry.display_token = secrets.token_urlsafe(24)
            entry.last_error = ""
            entry.viewer_ready.clear()
            entry.state = "connecting"
            entry.current_scene = self._home_scene_for(entry)
            self._closed_on_request = False
            query = urlencode({
                "screen_id": entry.screen_id,
                "token": entry.display_token,
                "autoclose": "1",
            })
            entry.agent_cmd_queue.put({
                "cmd": "open",
                "screen_id": entry.screen_id,
                "path": f"/screen?{query}",
            })
            ready_ev = entry.viewer_ready

        # Wait outside lock so SSE attach / stop() never deadlock
        wait = max(0.1, min(float(timeout_s), 20.0))
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            if cancel_event is not None and cancel_event.is_set():
                return _stopped_error()
            if not self.is_started():
                return _stopped_error()
            if ready_ev.wait(timeout=min(0.1, max(0.01, deadline - time.monotonic()))):
                break

        with self._lock:
            if not self._started or (cancel_event is not None and cancel_event.is_set()):
                return _stopped_error()
            if entry.last_error:
                return {
                    "ok": False,
                    "error": "browser_launch_failed",
                    "screen_id": entry.screen_id,
                    "name": entry.name,
                    "message": entry.last_error,
                }
            if not ready_ev.is_set():
                return {
                    "ok": True,
                    "action": "connect",
                    "screen_id": entry.screen_id,
                    "name": entry.name,
                    "state": entry.state,
                    "browser_ready": False,
                    "warning": "已通知目标电脑弹出全屏窗口，浏览器仍在启动中，请稍候 1–2 秒后再投屏",
                }
            entry.state = "connected"
            entry.connected_at = time.time()
            return {
                "ok": True,
                "action": "connect",
                "screen_id": entry.screen_id,
                "name": entry.name,
                "state": "connected",
                "browser_ready": True,
            }

    def disconnect(self, screen_id: str = "") -> dict[str, Any]:
        notify_list: list[tuple[ScreenEntry, list[queue.Queue[dict[str, Any]]]]] = []
        disconnected: list[dict[str, Any]] = []
        with self._lock:
            self._closed_on_request = True
            self._prune_stale_locked()
            target_key = (screen_id or "").strip()
            if target_key:
                entry, reason = self._find_screen_locked(target_key)
                if entry is None:
                    return {
                        "ok": False,
                        "error": reason,
                        "message": f'未找到在线屏幕 "{target_key}"',
                    }
                targets = [entry]
            else:
                targets = [e for e in self._screens.values() if e.state in ("connected", "connecting")]

            for entry in targets:
                clients = list(entry.sse_clients)
                notify_list.append((entry, clients))
                if entry.agent_connected:
                    entry.agent_cmd_queue.put({
                        "cmd": "close",
                        "screen_id": entry.screen_id,
                    })
                entry.state = "standby"
                entry.current_scene = None
                entry.viewer_ready.clear()
                disconnected.append({"screen_id": entry.screen_id, "name": entry.name})

        for entry, clients in notify_list:
            self._push_to_queues(
                clients,
                {"type": "disconnected", "screen_id": entry.screen_id, "autoclose": True},
            )

        return {
            "ok": True,
            "action": "disconnect",
            "disconnected": disconnected,
            "count": len(disconnected),
        }

    def _resolve_connected_target(self, screen_id: str = "") -> tuple[ScreenEntry | None, dict[str, Any] | None]:
        with self._lock:
            if not self._started:
                return None, _stopped_error()
            self._prune_stale_locked()
            target_key = (screen_id or "").strip()
            if target_key:
                entry, reason = self._find_screen_locked(target_key)
                if entry is None:
                    return None, {
                        "ok": False,
                        "error": reason,
                        "message": f'未找到在线屏幕 "{target_key}"',
                        "available_screens": [e.public_dict() for e in self._screens.values()],
                    }
                if entry.state != "connected":
                    return None, {
                        "ok": False,
                        "error": "screen_not_connected",
                        "screen_id": entry.screen_id,
                        "state": entry.state,
                        "message": f'屏幕 "{entry.name}" ({entry.screen_id}) 当前状态为 {entry.state}，请先调用 connect 连接后再投屏',
                    }
                return entry, None

            connected = [e for e in self._screens.values() if e.state == "connected"]
            if len(connected) == 1:
                return connected[0], None
            if len(connected) == 0:
                return None, {
                    "ok": False,
                    "error": "no_screen_connected",
                    "message": "当前没有已连接的屏幕，请先调用 connect 连接电脑屏幕",
                    "available_screens": [e.public_dict() for e in self._screens.values()],
                }
            return None, {
                "ok": False,
                "error": "multiple_screens_connected",
                "message": "当前同时连接了多块屏幕，请指定 screen_id",
                "connected_screens": [e.public_dict() for e in connected],
            }

    def _push_scene(self, entry: ScreenEntry, scene: dict[str, Any]) -> int:
        with self._lock:
            entry.current_scene = scene
            clients = list(entry.sse_clients)
        return self._push_to_queues(
            clients,
            {
                "type": "scene",
                "screen_id": entry.screen_id,
                "scene": scene,
            },
        )

    def show_text(self, args: dict[str, Any]) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        title = _clean_text(args.get("title"), 200)
        subtitle = _clean_text(args.get("subtitle"), 500)
        countdown_s = 0
        if args.get("countdown_s") is not None and str(args.get("countdown_s")).strip() != "":
            try:
                countdown_s = int(args.get("countdown_s"))
            except (TypeError, ValueError):
                return {"ok": False, "error": "invalid_countdown", "message": "countdown_s 必须是整数"}
            countdown_s = max(0, min(countdown_s, 86400))

        if not title and not subtitle and countdown_s <= 0:
            return {"ok": False, "error": "empty_content", "message": "请至少提供 title、subtitle 或 countdown_s"}

        now = time.time()
        scene = {
            "kind": "text",
            "title": title,
            "subtitle": subtitle,
            "countdown_s": countdown_s,
            "countdown_end_ms": int((now + countdown_s) * 1000) if countdown_s > 0 else None,
            "ts": now,
        }
        self._push_scene(entry, scene)
        return {
            "ok": True,
            "action": "show_text",
            "screen_id": entry.screen_id,
            "name": entry.name,
            "title": title,
            "countdown_s": countdown_s,
        }

    def show_image(self, args: dict[str, Any]) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        title = _clean_text(args.get("title"), 160)
        image_file = _clean_text(args.get("image_file"), 500)
        image_url = _clean_text(args.get("image_url"), 2000)

        local_path = image_file
        remote_url = image_url
        if not local_path and remote_url and _looks_like_local_path(remote_url):
            local_path = remote_url
            remote_url = ""

        resolved_url = ""
        if local_path:
            resolved, path_err = validate_local_media(local_path, ALLOWED_IMAGE_EXTS, MAX_IMAGE_BYTES)
            if path_err or resolved is None:
                return {"ok": False, "error": "invalid_image_path", "message": path_err}
            media_id = self.register_media_file(resolved, _guess_mime(resolved))
            resolved_url = f"/screen/media/{media_id}"
        elif remote_url:
            if not _is_safe_http_url(remote_url):
                return {"ok": False, "error": "invalid_image_url", "message": "image_url 必须以 http:// 或 https:// 开头"}
            resolved_url = remote_url
        else:
            return {"ok": False, "error": "empty_image", "message": "请提供 image_file 或 image_url"}

        scene = {
            "kind": "image",
            "title": title,
            "image_url": resolved_url,
            "ts": time.time(),
        }
        self._push_scene(entry, scene)
        return {
            "ok": True,
            "action": "show_image",
            "screen_id": entry.screen_id,
            "name": entry.name,
            "image_url": resolved_url,
        }

    def show_video(self, args: dict[str, Any]) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        title = _clean_text(args.get("title"), 160)
        video_file = _clean_text(args.get("video_file"), 500)
        video_url = _clean_text(args.get("video_url"), 2000)

        local_path = video_file
        remote_url = video_url
        if not local_path and remote_url and _looks_like_local_path(remote_url):
            local_path = remote_url
            remote_url = ""

        resolved_url = ""
        if local_path:
            resolved, path_err = validate_local_media(local_path, ALLOWED_VIDEO_EXTS, MAX_VIDEO_BYTES)
            if path_err or resolved is None:
                return {"ok": False, "error": "invalid_video_path", "message": path_err}
            media_id = self.register_media_file(resolved, _guess_mime(resolved))
            resolved_url = f"/screen/media/{media_id}"
        elif remote_url:
            if not _is_safe_http_url(remote_url):
                return {"ok": False, "error": "invalid_video_url", "message": "video_url 必须以 http:// 或 https:// 开头"}
            resolved_url = remote_url
        else:
            return {"ok": False, "error": "empty_video", "message": "请提供 video_file 或 video_url"}

        scene = {
            "kind": "video",
            "title": title,
            "video_url": resolved_url,
            "ts": time.time(),
        }
        self._push_scene(entry, scene)
        return {
            "ok": True,
            "action": "show_video",
            "screen_id": entry.screen_id,
            "name": entry.name,
            "video_url": resolved_url,
        }

    def show_stream(
        self,
        args: dict[str, Any],
        relay: RosStreamRelay,
        *,
        default_input_topic: str = "",
    ) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        topic = _clean_text(args.get("input_topic"), 200) or (default_input_topic or "").strip()
        if not topic:
            return {
                "ok": False,
                "error": "topic_required",
                "message": "请提供 input_topic，或在画布上将上游视频/数据流连接到 remote_screen 卡片",
            }
        title = _clean_text(args.get("title"), 160)
        fmt_hint = _clean_text(args.get("stream_format"), 32)
        sub_res = relay.subscribe(topic, fmt=fmt_hint)
        if not sub_res.get("ok"):
            return sub_res

        stream_format = sub_res["format"]
        stream_url = None
        if stream_format == "image/jpeg":
            q = urlencode({
                "screen_id": entry.screen_id,
                "token": entry.display_token,
                "ts": str(int(time.time() * 1000)),
            })
            stream_url = f"/screen/stream.mjpeg?{q}"

        scene = {
            "kind": "stream",
            "stream_format": stream_format,
            "topic": topic,
            "title": title,
            "stream_url": stream_url,
            "ts": time.time(),
        }
        self._push_scene(entry, scene)
        res: dict[str, Any] = {
            "ok": True,
            "action": "show_stream",
            "screen_id": entry.screen_id,
            "name": entry.name,
            "topic": topic,
            "stream_format": stream_format,
            "ros_active": sub_res.get("ros_active", False),
        }
        if sub_res.get("warning"):
            res["warning"] = sub_res["warning"]
        return res

    def show_url(self, args: dict[str, Any]) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        url = _clean_text(args.get("url"), 2000)
        title = _clean_text(args.get("title"), 160)
        if not _is_safe_http_url(url):
            return {"ok": False, "error": "invalid_url", "message": "url 必须以 http:// 或 https:// 开头"}

        scene = {
            "kind": "url",
            "url": url,
            "title": title,
            "ts": time.time(),
        }
        self._push_scene(entry, scene)
        return {
            "ok": True,
            "action": "show_url",
            "screen_id": entry.screen_id,
            "name": entry.name,
            "url": url,
        }

    def clear(self, args: dict[str, Any]) -> dict[str, Any]:
        entry, err = self._resolve_connected_target(args.get("screen_id", ""))
        if err or entry is None:
            return err or _stopped_error()

        with self._lock:
            scene = self._home_scene_for(entry)
        self._push_scene(entry, scene)
        return {
            "ok": True,
            "action": "clear",
            "screen_id": entry.screen_id,
            "name": entry.name,
        }


# ── Driver Plugin ─────────────────────────────────────────────────────────────

_CONFIG_KEYS = ("screen_id", "pair_code")


class RemoteScreenPlugin:
    """MCP actuator plugin for casting data streams & media onto paired PC screens."""

    PREFIX = "remote_screen"

    def __init__(self, cfg: dict | None = None, *, port: int = 15750) -> None:
        cfg = dict(cfg or {})
        self._lock = threading.Lock()
        self._port = int(port)
        paired_file = str(cfg.get("paired_file") or DEFAULT_PAIRED_PATH)
        self._cfg: dict[str, str] = {
            "screen_id": normalize_screen_id(str(cfg.get("screen_id") or "")),
            "pair_code": _clean_text(cfg.get("pair_code"), 64),
        }
        self.hub = ScreenHub(paired_file=paired_file)
        if not self._cfg["screen_id"]:
            self._cfg["screen_id"] = self.hub.get_selected_screen_id()
        self.relay = RosStreamRelay()
        self.relay.set_json_callback(self.hub.broadcast_stream_data)
        self._wired_topic: str = ""
        self._stop_event = threading.Event()

    def get_tool(self) -> dict[str, Any]:
        with self._lock:
            saved_sid = self._cfg["screen_id"]
        choices = self.hub.form_choices(saved_screen_id=saved_sid)

        actions = {
            "start": (["input_topic"], "Start remote_screen card"),
            "stop": ([], "Stop remote_screen card, close stream relay, and disconnect screens"),
            "info": ([], "Return current card state, online screens, and active stream"),
            "config": (list(_CONFIG_KEYS), "Save the paired screen and the pair code shown on it"),
            "list_screens": ([], "List online and paired PC screens"),
            "connect": (["screen_id"], "Connect to a paired PC screen and open its fullscreen stage"),
            "disconnect": (["screen_id"], "Disconnect and close the PC fullscreen window"),
            "show_text": (["title", "subtitle", "countdown_s", "screen_id"], "Display large text or countdown"),
            "show_image": (["image_file", "image_url", "title", "screen_id"], "Display an image from file or URL"),
            "show_video": (["video_file", "video_url", "title", "screen_id"], "Play a video from file or URL"),
            "show_stream": (["input_topic", "title", "screen_id"], "Cast a wired ROS 2 image/jpeg or data/json stream"),
            "show_url": (["url", "title", "screen_id"], "Display an http:// or https:// web page"),
            "clear": (["screen_id"], "Clear current stage content while staying connected"),
        }
        props = {
            "screen_id": {"type": "string", "description": "Target PC screen ID or name (optional when paired/single screen)"},
            "title": {"type": "string", "description": "Title text"},
            "subtitle": {"type": "string", "description": "Subtitle or body text"},
            "countdown_s": {"type": "integer", "minimum": 0, "maximum": 86400, "description": "Optional countdown in seconds"},
            "image_file": {
                "type": "string",
                "format": "file",
                "accept": "image/*",
                "description": "Upload image file or robot local path (/work/uploads, /work, /tmp)",
            },
            "image_url": {"type": "string", "description": "Image HTTP(S) URL or local path"},
            "video_file": {
                "type": "string",
                "format": "file",
                "accept": "video/*",
                "description": "Upload video file or robot local path (/work/uploads, /work, /tmp)",
            },
            "video_url": {"type": "string", "description": "Video HTTP(S) URL or local path"},
            "input_topic": {"type": "string", "description": "ROS 2 topic to stream (defaults to canvas-wired topic)"},
            "url": {"type": "string", "description": "Web page URL (http:// or https:// only)"},
        }
        schema = action_schema(actions, props)
        schema["x-action-params"]["list_screens"]["readOnly"] = True

        definition = tool(
            self.PREFIX,
            "actuator",
            (
                "Remote PC screen casting: connect to a paired PC monitor and display text, images, "
                "videos, live ROS 2 image/JSON streams, or HTTP(S) web pages; call disconnect when done."
            ),
            schema,
            topic_in=[
                {"format": "image/jpeg"},
                {"format": "data/json"},
            ],
        )
        definition["configSchema"] = {
            "type": "object",
            "properties": {
                "screen_id": {
                    "type": "string",
                    "title": "已配对屏幕",
                    "scope": "shared",
                    "oneOf": choices["options"]["screen_id"],
                    "description": choices["help"]["screen_id"],
                    "x-options-action": "pair",
                },
                "pair_code": {
                    "type": "string",
                    "title": "配对码",
                    "scope": "shared",
                    "format": "password",
                    "x-sensitive": True,
                    "description": "填写目标电脑窗口里显示的配对码，再点「已配对屏幕」右侧的按钮。只会配对显示这个码的那一台。",
                },
            },
        }
        return definition

    def start(self) -> None:
        self._stop_event.clear()
        self.hub.set_started(True)

    def stop(self) -> None:
        self._stop_event.set()
        self.hub.set_started(False)
        self.relay.unsubscribe()
        self.hub.disconnect()

    def dispatch(self, action: str, args: dict[str, Any] | None = None) -> dict[str, Any]:
        args = dict(args or {})
        act = (action or "info").strip()

        if act == "start":
            self._stop_event.clear()
            self.hub.set_started(True)
            raw_topic = _clean_text(args.get("input_topic"), 200)
            if not raw_topic:
                topics = args.get("input_topics")
                if isinstance(topics, list) and topics:
                    raw_topic = _clean_text(topics[0], 200)
            with self._lock:
                if raw_topic:
                    self._wired_topic = raw_topic
                wired = self._wired_topic
            listing = self.hub.list_screens()
            return {
                "state": "ready",
                "wired_topic": wired or None,
                "online_screens": listing["total_count"],
                "connected_screens": listing["connected_count"],
            }

        if act == "stop":
            self._stop_event.set()
            self.hub.set_started(False)
            self.relay.unsubscribe()
            res = self.hub.disconnect()
            return {
                "state": "idle",
                "disconnected": res.get("disconnected", []),
            }

        if act == "info":
            listing = self.hub.list_screens()
            stream_info = self.relay.status()
            with self._lock:
                saved_sid = self._cfg["screen_id"]
                wired = self._wired_topic
            return {
                "state": "ready" if self.hub.is_started() else "idle",
                "paired_screen_id": saved_sid or None,
                "wired_topic": wired or None,
                "stream": stream_info,
                "screens": listing["screens"],
                "paired_offline": listing["paired_offline"],
                "connected_count": listing["connected_count"],
                "total_count": listing["total_count"],
                "topic_in": (
                    [{"topic": wired, "format": stream_info.get("format") or _infer_stream_format_from_topic(wired)}]
                    if wired
                    else [{"format": "image/jpeg"}, {"format": "data/json"}]
                ),
            }

        if act == "config":
            with self._lock:
                if "screen_id" in args:
                    self._cfg["screen_id"] = normalize_screen_id(str(args.get("screen_id") or ""))
                if "pair_code" in args:
                    self._cfg["pair_code"] = _clean_text(args.get("pair_code"), 64)
                sid = self._cfg["screen_id"]
            self.hub.set_selected_screen_id(sid)
            return {"status": "ok", "adapter_ok": True, "screen_id": sid or None}

        if act == "pair":
            with self._lock:
                saved_sid = self._cfg["screen_id"]
                code = args.get("pair_code") or self._cfg["pair_code"]
            res = self.hub.pair_screen(code, port=self._port, saved_screen_id=saved_sid)
            if res["paired_count"]:
                with self._lock:
                    self._cfg["screen_id"] = str(res["selected_screen_id"])
            return res

        if act == "list_screens":
            return self.hub.list_screens()

        if act == "connect":
            with self._lock:
                default_sid = self._cfg["screen_id"]
            raw_timeout = args.get("timeout_s")
            try:
                timeout_s = CONNECT_WAIT_DEFAULT_S if raw_timeout is None else float(raw_timeout)
            except (TypeError, ValueError):
                timeout_s = CONNECT_WAIT_DEFAULT_S
            return self.hub.connect(
                args.get("screen_id", ""),
                default_screen_id=default_sid,
                timeout_s=timeout_s,
                cancel_event=self._stop_event,
            )

        if act == "disconnect":
            return self.hub.disconnect(args.get("screen_id", ""))

        if act == "show_text":
            return self.hub.show_text(args)

        if act == "show_image":
            return self.hub.show_image(args)

        if act == "show_video":
            return self.hub.show_video(args)

        if act == "show_stream":
            with self._lock:
                wired = self._wired_topic
            return self.hub.show_stream(args, self.relay, default_input_topic=wired)

        if act == "show_url":
            return self.hub.show_url(args)

        if act == "clear":
            return self.hub.clear(args)

        return {"status": "error", "code": "bad_action", "error": f"Unsupported action: {act}"}
