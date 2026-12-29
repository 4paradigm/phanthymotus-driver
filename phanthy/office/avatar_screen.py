"""avatar_screen: a talking character on the paired screen that follows the conversation.

    tts    ── audio/pcm-16k ──> avatar_screen ──SSE──> screen/avatar/ (mouth follows the sound)
    asr    ── data/json ──────>       │                (what the person said)
    agent-core system hooks ──────────┘                (heard / thinking / speaking / idle)

The card only relays; how it looks is decided by the page. Screens, pairing and the browser
window belong to `remote_screen`: the character is the screen's home scene, so whatever
`remote_screen` casts covers it and `clear` brings it back.

The caption of the robot's reply is the `text` parameter of the `on_speaking` hook. While the
speaker's hook carries none, the page shows a voice animation instead of the words.
"""

from __future__ import annotations

import base64
import json
import os
import threading
import time
import uuid
from typing import Any, Callable

from common.vendor_runtime import action_schema, tool
from remote_screen import ScreenHub, _clean_text, _is_safe_http_url

AUDIO_FORMAT = "audio/pcm-16k"
TEXT_FORMAT = "data/json"
# Published by the TTS cards on the audio topic after the last frame of an utterance.
AUDIO_EOF_MAGIC = b"\x01\x00\xff\xff\x01\x00\xff\xff"
MAX_TEXT_CHARS = 600
MAX_ITEMS = 40
RETRY_S = 3.0
# After asking the PC to open its browser: opening again would close the one still starting.
REOPEN_S = 20.0

_HOOK_EVENTS = {
    "on_kws_wakeup": "wake",
    "on_hearing": "hearing",
    "on_thinking": "thinking",
    "on_speaking": "speaking",
    "on_idle": "idle",
    "on_error": "idle",
}
_DEFAULTS: dict[str, Any] = {
    "brand": "Phanthy Motus",
    "title": "你好",
    "subtitle": "直接跟我说",
    "items": [],
    "mouth_delay_ms": 0,
    "play_sound": False,
}


def parse_items(raw: Any) -> tuple[list[dict[str, str]], list[str]]:
    """List of {title, image_url?, note?} dicts -> (items, entries that could not be used)."""
    if raw is None:
        return [], []
    if not isinstance(raw, list):
        return [], [json.dumps(raw, ensure_ascii=False)]
    items: list[dict[str, str]] = []
    rejected: list[str] = []
    for entry in raw:
        item = {
            "title": _clean_text(entry.get("title"), 40),
            "image_url": _clean_text(entry.get("image_url"), 2000),
            "note": _clean_text(entry.get("note"), 40),
        } if isinstance(entry, dict) else {}
        url = item.get("image_url")
        if not item.get("title") or (url and not _is_safe_http_url(url)) or len(items) >= MAX_ITEMS:
            rejected.append(json.dumps(entry, ensure_ascii=False))
            continue
        items.append(item)
    return items, rejected


class ConversationTap:
    """Subscribes to the wired topics and tells speech from transcript by their ROS type.

    Agent Core passes several inputs as a plain list of topics, without saying which port
    each belongs to.
    """

    def __init__(self, topics: list[str], on_audio: Callable[[bytes], None], on_text: Callable[[str], None]) -> None:
        self._on_audio = on_audio
        self._on_text = on_text
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._formats: dict[str, str] = {topic: "" for topic in topics}
        self._error = ""
        self._thread = threading.Thread(target=self._run, name="avatar_screen_ros", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=3.0)

    def status(self) -> tuple[dict[str, str], str]:
        with self._lock:
            return dict(self._formats), self._error

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
        except ImportError as exc:
            with self._lock:
                self._error = f"ROS 2 is not available: {exc}"
            return
        ctx = Context()
        node = None
        executor = None
        try:
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", "42")))
            node = Node(f"avatar_screen_{uuid.uuid4().hex[:6]}", context=ctx)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            next_lookup = 0.0
            while not self._stop.is_set():
                if time.monotonic() >= next_lookup:
                    next_lookup = time.monotonic() + 1.0
                    self._subscribe_new(node)
                executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            with self._lock:
                self._error = f"{type(exc).__name__}: {str(exc)[:160]}"
            print(f"[avatar_screen] ROS relay stopped: {type(exc).__name__}: {exc}", flush=True)
        finally:
            if executor is not None:
                executor.shutdown(timeout_sec=1.0)
            if node is not None:
                node.destroy_node()
            if ctx.ok():
                ctx.shutdown()

    def _subscribe_new(self, node) -> None:
        with self._lock:
            waiting = [topic for topic, fmt in self._formats.items() if not fmt]
        if not waiting:
            return
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        types = dict(node.get_topic_names_and_types())
        for topic in waiting:
            # Same QoS as the publishers in perception's tts / asr.
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=200,
                durability=DurabilityPolicy.VOLATILE,
            )
            if "audio_msgs/msg/AudioChunk" in types.get(topic, ()):
                from audio_msgs.msg import AudioChunk

                node.create_subscription(AudioChunk, topic, lambda msg: self._on_audio(bytes(msg.data)), qos)
                found = AUDIO_FORMAT
            elif "std_msgs/msg/String" in types.get(topic, ()):
                from std_msgs.msg import String

                node.create_subscription(String, topic, lambda msg: self._on_text(msg.data), qos)
                found = TEXT_FORMAT
            else:
                continue
            with self._lock:
                self._formats[topic] = found


class AvatarScreenPlugin:
    PREFIX = "avatar_screen"

    def __init__(self, cfg: dict | None, hub: ScreenHub, *, tap_factory=ConversationTap) -> None:
        self.hub = hub
        self._tap_factory = tap_factory
        self._lock = threading.Lock()
        self._cfg = {**_DEFAULTS, **{k: v for k, v in (cfg or {}).items() if k in _DEFAULTS}}
        self._item: dict[str, str] | None = None
        self._topics: list[str] = []
        self._tap: ConversationTap | None = None
        self._stop = threading.Event()
        self._stop.set()

    # ── Card definition ───────────────────────────────────────────────────────

    def get_tool(self) -> dict[str, Any]:
        schema = action_schema(
            {
                "show_item": (["title", "note", "image_url"],
                              "Show one item (e.g. the drink being talked about) next to the character"),
                "hide_item": ([], "Take the item off the screen"),
            },
            {
                "title": {"type": "string", "description": "Name of the item"},
                "note": {"type": "string", "description": "One short line under the name"},
                "image_url": {"type": "string", "description": "Picture of the item, http(s) URL"},
            },
        )
        schema["x-action-params"]["show_item"]["required"] = ["title"]
        # Undeclared, an item would wait for the robot to finish the sentence it belongs to.
        schema["x-resource"] = "avatar_screen"
        # `agent_state` is for the framework only, so it is not declared to the LLM
        # (README_dev § System Hooks; same as agibot/A3 face_play).
        schema["x-hooks"] = {
            hook: {"action": "agent_state", "params": {"hook_id": hook}} for hook in _HOOK_EVENTS
        }
        definition = tool(
            self.PREFIX,
            "actuator",
            "Talking character on the paired screen. It follows the conversation by itself: "
            "listens, thinks, and moves its mouth to the robot's speech. Only the item next to "
            "it is shown on request.",
            schema,
            topic_in=[
                {"format": AUDIO_FORMAT, "desc": "机器人的语音（TTS 输出），用来对口型"},
                {"format": TEXT_FORMAT, "desc": "顾客说的话（ASR 输出），显示成对话"},
            ],
        )
        definition["configSchema"] = {
            "type": "object",
            "properties": {
                "brand": {"type": "string", "title": "左上角名称", "scope": "shared", "default": _DEFAULTS["brand"]},
                "title": {"type": "string", "title": "待机大字", "scope": "shared",
                          "default": _DEFAULTS["title"], "description": "没人说话时显示"},
                "subtitle": {"type": "string", "title": "待机小字", "scope": "shared", "default": _DEFAULTS["subtitle"]},
                "items": {
                    "type": "array", "title": "待机展示", "scope": "shared", "default": [],
                    "items": {
                        "type": "object",
                        "properties": {
                            "title": {"type": "string"},
                            "image_url": {"type": "string"},
                            "note": {"type": "string"},
                        },
                        "required": ["title"],
                    },
                    "description": (
                        '如 [{"title": "热美式", "image_url": "https://…", "note": "热"}]，'
                        f"最多 {MAX_ITEMS} 个，超过 6 个会自动滚动；留空列表就不显示"
                    ),
                },
                "mouth_delay_ms": {"type": "integer", "title": "口型延后（毫秒）", "scope": "shared",
                                   "minimum": 0, "maximum": 3000, "default": 0,
                                   "description": "嘴比扬声器的声音先动时调大，蓝牙音响通常要几百毫秒"},
                "play_sound": {"type": "boolean", "title": "由屏幕出声", "scope": "shared", "default": False,
                               "description": "接了扬声器卡就保持关闭，否则会听到两遍"},
            },
        }
        return definition

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Driver start: nothing to do until the card is started from the canvas."""

    def stop(self) -> None:
        if not self._halt():
            return
        on_show = self._on_screen()
        self.hub.set_home_scene(None)
        if on_show:
            self.hub.disconnect()

    def _halt(self) -> bool:
        """Stop listening and reopening; the screen is left as it is. False if it was not running."""
        with self._lock:
            tap, self._tap = self._tap, None
            was_running = not self._stop.is_set()
            self._stop.set()
            self._item = None
        if tap is not None:
            tap.stop()
        return was_running

    def _on_screen(self) -> bool:
        return any(s["scene"] == "avatar" for s in self.hub.list_screens()["screens"])

    def _start_card(self, args: dict[str, Any]) -> dict[str, Any]:
        topics = args.get("input_topics") or [args.get("input_topic")]
        topics = list(dict.fromkeys(t.strip() for t in topics if isinstance(t, str) and t.strip()))
        self._halt()
        stop = threading.Event()
        tap = self._tap_factory(topics, self._on_audio, self._on_text) if topics else None
        with self._lock:
            self._stop = stop
            self._topics = topics
            self._tap = tap
        self.hub.set_started(True)
        self.hub.set_home_scene(self._scene())
        if tap is not None:
            tap.start()
        threading.Thread(target=self._keep_open, args=(stop,), name="avatar_screen_open", daemon=True).start()
        return self._info()

    def _keep_open(self, stop: threading.Event) -> None:
        """Open the paired screen, and again after the PC or its browser restarted."""
        delay = 0.0
        opened = False
        while not stop.wait(delay):
            delay = RETRY_S
            if self.hub.list_screens()["connected_count"]:
                opened = True
                continue
            if opened and self.hub.closed_on_request():
                continue
            result = self.hub.connect(cancel_event=stop)
            opened = opened or bool(result.get("ok"))
            if result.get("browser_ready") is False or result.get("error") == "browser_launch_failed":
                delay = REOPEN_S

    # ── Relay ─────────────────────────────────────────────────────────────────

    def _running(self) -> bool:
        with self._lock:
            return not self._stop.is_set()

    def _send(self, event: str, **data: Any) -> None:
        self.hub.broadcast_avatar({"event": event, **data})

    def _on_audio(self, data: bytes) -> None:
        if data == AUDIO_EOF_MAGIC:
            self._send("audio_end")
        elif data:
            self._send("audio", pcm=base64.b64encode(data).decode("ascii"))

    def _on_text(self, raw: str) -> None:
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        if payload.get("wake_only"):
            self._send("wake")
            return
        text = _clean_text(payload.get("text"), MAX_TEXT_CHARS)
        if text:
            self._send("user", text=text)

    def _agent_state(self, args: dict[str, Any]) -> dict[str, Any]:
        event = _HOOK_EVENTS.get(str(args.get("hook_id") or ""))
        if event is None:
            return {"status": "error", "code": "bad_hook", "error": f"Unknown hook: {args.get('hook_id')}"}
        # Hooks reach every online device, also when this card is not on the canvas.
        if not self._running():
            return {"state": "idle"}
        if event == "speaking":
            self._send(event, text=_clean_text(args.get("text"), MAX_TEXT_CHARS))
        else:
            self._send(event)
        return {"state": "running", "event": event}

    # ── Actions ───────────────────────────────────────────────────────────────

    def _scene(self) -> dict[str, Any]:
        with self._lock:
            cfg = dict(self._cfg)
            item = self._item
        items, _ = parse_items(cfg["items"])
        return {**cfg, "kind": "avatar", "items": items, "item": item, "ts": time.time()}

    def _set_item(self, item: dict[str, str] | None) -> dict[str, Any]:
        if not self._running():
            return {"status": "error", "code": "card_stopped", "error": "avatar_screen is not started"}
        with self._lock:
            self._item = item
        self.hub.set_home_scene(self._scene(), redraw=False)
        self._send("item", item=item)
        return {"status": "ok", "item": item, "on_screen": self._on_screen()}

    def _info(self) -> dict[str, Any]:
        with self._lock:
            tap, topics = self._tap, list(self._topics)
            running = not self._stop.is_set()
        formats, error = tap.status() if tap is not None else ({}, "")
        listing = self.hub.list_screens()
        info: dict[str, Any] = {
            "state": "running" if running else "idle",
            "screens": listing["screens"],
            "topic_in": (
                [{"topic": t, "format": formats.get(t) or None} for t in topics]
                if running and topics else [{"format": AUDIO_FORMAT}, {"format": TEXT_FORMAT}]
            ),
        }
        if running and not listing["connected_count"]:
            info["warning"] = "大屏还没打开，会自动重试。一直没出现时，先在 remote_screen 的设置里配对，并保持电脑上的待机程序运行"
        if error:
            info["warning"] = error
        return info

    def _config(self, args: dict[str, Any]) -> dict[str, Any]:
        items, rejected = parse_items(args.get("items", self._cfg["items"]))
        if rejected:
            return {"status": "error", "code": "bad_items",
                    "error": f"待机展示第一条有问题的是「{rejected[0][:60]}」：须为包含 title 的对象列表，image_url 为 http(s) 网址，最多 {MAX_ITEMS} 个"}
        try:
            delay = min(3000, max(0, int(args.get("mouth_delay_ms", self._cfg["mouth_delay_ms"]) or 0)))
        except (TypeError, ValueError):
            return {"status": "error", "code": "bad_delay", "error": "口型延后要填毫秒数"}
        with self._lock:
            for key in ("brand", "title", "subtitle"):
                if key in args:
                    self._cfg[key] = str(args[key] or "")[:2000]
            if "items" in args:
                self._cfg["items"] = items
            self._cfg["mouth_delay_ms"] = delay
            if "play_sound" in args:
                self._cfg["play_sound"] = args["play_sound"] in (True, "true", "True", 1, "1")
        if self._running():
            self.hub.set_home_scene(self._scene())
        return {"status": "ok"}

    def dispatch(self, action: str, args: dict[str, Any] | None = None) -> dict[str, Any]:
        args = dict(args or {})
        act = (action or "info").strip()
        if act == "start":
            return self._start_card(args)
        if act == "stop":
            self.stop()
            return {"state": "idle"}
        if act == "info":
            return self._info()
        if act == "config":
            return self._config(args)
        if act == "agent_state":
            return self._agent_state(args)
        if act == "show_item":
            title = _clean_text(args.get("title"), 40)
            url = _clean_text(args.get("image_url"), 2000)
            if not title:
                return {"status": "error", "code": "title_required", "error": "title is required"}
            if url and not _is_safe_http_url(url):
                return {"status": "error", "code": "invalid_url", "error": "image_url must be http:// or https://"}
            return self._set_item({"title": title, "note": _clean_text(args.get("note"), 60), "image_url": url})
        if act == "hide_item":
            return self._set_item(None)
        return {"status": "error", "code": "bad_action", "error": f"Unsupported action: {act}"}
