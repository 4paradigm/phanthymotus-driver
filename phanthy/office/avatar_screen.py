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
import hmac
import json
import os
import secrets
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
_ORDER_HOOKS = ("on_order_updated", "on_order_closed")
_TERMINAL_ORDER_STATUSES = frozenset({
    "FULFILLED", "CANCELLED", "EXPIRED", "REFUNDED", "PARTIAL_REFUNDED",
    "REFUND_MANUAL", "MANUAL_REVIEW",
})
_TERMINAL_ORDER_HOLD_S: dict[str, float] = {
    "FULFILLED": 8.0,
    "REFUNDED": 10.0,
    "PARTIAL_REFUNDED": 10.0,
    "REFUND_MANUAL": 10.0,
    "MANUAL_REVIEW": 10.0,
    "CANCELLED": 5.0,
    "EXPIRED": 5.0,
}
MAX_ORDER_ITEMS = 20
_DEFAULTS: dict[str, Any] = {
    "brand": "Phanthy Motus",
    "title": "你好",
    "subtitle": "直接跟我说",
    "items": [],
    "order_tools": [],
    "mouth_delay_ms": 0,
    "play_sound": False,
}
_SAFE_QR_SCHEMES = frozenset({"https", "weixin", "alipays"})


def _is_safe_payment_qr_url(url: str, *, is_mock: bool = False) -> bool:
    """Allow only known payment QR URI schemes; reject javascript:, data:, file:, or control chars."""
    text = str(url or "").strip()
    if not text or len(text) > 1024 or any(ord(c) < 32 or c.isspace() for c in text):
        return False
    lower = text.lower()
    if lower.startswith("https://"):
        return _is_safe_http_url(text)
    scheme, sep, rest = lower.partition("://")
    if not sep or not rest:
        return False
    if scheme in _SAFE_QR_SCHEMES:
        return True
    if is_mock and scheme == "mockpay":
        # Trust boundary: `order_overlay` is only reachable via loopback Agent Core hooks.
        return True
    return False


def _safe_int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _safe_float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def sanitize_order_view(raw: dict[str, Any]) -> dict[str, Any] | None:
    """Validate and trim an Agent Core OrderView payload for safe TV rendering."""
    order_id = _clean_text(raw.get("order_id"), 80)
    if not order_id:
        return None
    status = _clean_text(raw.get("status"), 40).upper() or "AWAITING_PAYMENT"
    items_out: list[dict[str, Any]] = []
    for it in (raw.get("items") or [])[:MAX_ORDER_ITEMS]:
        if not isinstance(it, dict):
            continue
        items_out.append({
            "item_key": _clean_text(it.get("item_key"), 40),
            "name": _clean_text(it.get("name"), 60),
            "qty": max(1, _safe_int(it.get("qty"), 1)),
            "subtotal_fen": max(0, _safe_int(it.get("subtotal_fen"), 0)),
            "fulfill_status": _clean_text(it.get("fulfill_status"), 24).upper() or "PENDING",
            "refund_status": _clean_text(it.get("refund_status"), 24).upper() or "NONE",
        })
    raw_pay = raw.get("payment")
    payment_out: dict[str, Any] | None = None
    is_mock = bool(raw.get("is_mock", False))
    if isinstance(raw_pay, dict) and raw_pay.get("qr_code_url"):
        qr_url = str(raw_pay.get("qr_code_url") or "").strip()
        render_mode = _clean_text(raw_pay.get("qr_render_mode"), 20).lower()
        if render_mode not in ("encode_qr", "image_url"):
            render_mode = "encode_qr"
        if render_mode == "image_url":
            if not (qr_url.lower().startswith("https://") and _is_safe_http_url(qr_url)):
                return None
        elif not _is_safe_payment_qr_url(qr_url, is_mock=is_mock):
            return None
        payment_out = {
            "out_trade_no": _clean_text(raw_pay.get("out_trade_no"), 80),
            "qr_code_url": qr_url,
            "qr_render_mode": render_mode,
            "provider_label": _clean_text(raw_pay.get("provider_label"), 60),
            "attempt_status": _clean_text(raw_pay.get("attempt_status"), 24).upper(),
            "expires_at": _safe_float(raw_pay.get("expires_at"), 0.0),
        }
    raw_pc = raw.get("pending_change")
    pending_out: dict[str, Any] | None = None
    if isinstance(raw_pc, dict) and (raw_pc.get("summary_text") or raw_pc.get("change_type")):
        pending_out = {
            "change_type": _clean_text(raw_pc.get("change_type"), 24).upper(),
            "summary_text": _clean_text(raw_pc.get("summary_text"), 240),
            "new_total_fen": _safe_int(raw_pc["new_total_fen"], 0) if raw_pc.get("new_total_fen") is not None else None,
            "expires_at": _safe_float(raw_pc.get("expires_at"), 0.0),
        }
    return {
        "order_id": order_id,
        "mcp_id": _clean_text(raw.get("mcp_id"), 80),
        "tool_name": _clean_text(raw.get("tool_name"), 80),
        "display_code": _clean_text(raw.get("display_code"), 24) or order_id[-4:].upper(),
        "merchant_name": _clean_text(raw.get("merchant_name"), 80) or "PhanthyMotus 商户",
        "status": status,
        "is_mock": is_mock,
        "currency": _clean_text(raw.get("currency"), 8).upper() or "CNY",
        "total_fen": max(0, _safe_int(raw.get("total_fen"), 0)),
        "paid_fen": max(0, _safe_int(raw.get("paid_fen"), 0)),
        "refunded_fen": max(0, _safe_int(raw.get("refunded_fen"), 0)),
        "expires_at": _safe_float(raw.get("expires_at"), 0.0),
        "updated_at": _safe_float(raw.get("updated_at"), time.time()),
        "items": items_out,
        "payment": payment_out,
        "pending_change": pending_out,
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
        self._order: dict[str, Any] | None = None
        self._order_clear_timer: threading.Timer | None = None
        # Per-process unguessable token embedded ONLY in x-hooks params (never exposed to LLM)
        # so prompt-injected or peer direct calls cannot forge payment QRs on the public TV.
        self._hook_token = secrets.token_urlsafe(24)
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
        # `agent_state` and `order_overlay` are for the framework only, so neither is declared to
        # the LLM (README_dev § System Hooks; LLM can never forge payment QRs or paid states).
        schema["x-hooks"] = {
            **{hook: {"action": "agent_state", "params": {"hook_id": hook}} for hook in _HOOK_EVENTS},
            **{
                hook: {
                    "action": "order_overlay",
                    "params": {"hook_id": hook, "_hook_token": self._hook_token},
                }
                for hook in _ORDER_HOOKS
            },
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
                "order_tools": {
                    "type": "array", "title": "接收订单的付费设备（留空接收全部）", "scope": "shared", "default": [],
                    "items": {"type": "string"},
                    "description": '多门店/多设备时可填工具名或 mcp_id/tool_name（如 ["coffee_maker"]），只显示对应设备的收款码',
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
            self._order = None
            timer, self._order_clear_timer = self._order_clear_timer, None
        if timer is not None:
            timer.cancel()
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

    def _schedule_order_clear(self, order_id: str, delay_s: float) -> None:
        def _clear() -> None:
            with self._lock:
                if self._stop.is_set() or not self._order or self._order.get("order_id") != order_id:
                    return
                self._order = None
                self._order_clear_timer = None
            self.hub.set_home_scene(self._scene(), redraw=False)
            self._send("order", order=None)

        timer = threading.Timer(max(0.05, float(delay_s)), _clear)
        timer.daemon = True
        with self._lock:
            old, self._order_clear_timer = self._order_clear_timer, timer
        if old is not None:
            old.cancel()
        timer.start()

    def _order_overlay(self, args: dict[str, Any]) -> dict[str, Any]:
        supplied_token = str(args.get("_hook_token") or "")
        if not supplied_token or not hmac.compare_digest(supplied_token, self._hook_token):
            return {
                "status": "error",
                "code": "unauthorized_hook",
                "error": "order_overlay requires a valid internal x-hooks token",
            }
        hook_id = str(args.get("hook_id") or "")
        if hook_id not in _ORDER_HOOKS:
            return {"status": "error", "code": "bad_hook", "error": f"Unknown order hook: {hook_id}"}
        if not self._running():
            return {"state": "idle"}

        if hook_id == "on_order_closed":
            order_id = _clean_text(args.get("order_id"), 80)
            status = _clean_text(args.get("status"), 40).upper()
            src_mcp = _clean_text(args.get("mcp_id"), 80)
            src_tool = _clean_text(args.get("tool_name"), 80)
            with self._lock:
                allowed_sources = [str(s).strip() for s in (self._cfg.get("order_tools") or []) if str(s).strip()]
                cur = dict(self._order) if self._order else None
            if allowed_sources:
                eff_mcp = src_mcp or (cur or {}).get("mcp_id", "")
                eff_tool = src_tool or (cur or {}).get("tool_name", "")
                candidates = {eff_tool, eff_mcp, f"{eff_mcp}/{eff_tool}" if eff_mcp and eff_tool else ""}
                if not any(s in candidates for s in allowed_sources):
                    return {"state": "running", "ignored": True, "reason": "filtered_order_source"}
            with self._lock:
                cur = dict(self._order) if self._order else None
                if not cur or (order_id and cur.get("order_id") != order_id):
                    return {"state": "running", "ignored": True}
                if status:
                    cur["status"] = status
                self._order = cur
            self.hub.set_home_scene(self._scene(), redraw=False)
            self._send("order", order=cur)
            self._schedule_order_clear(cur["order_id"], _TERMINAL_ORDER_HOLD_S.get(cur["status"], 5.0))
            return {"state": "running", "order_id": cur["order_id"], "status": cur["status"], "on_screen": self._on_screen()}

        view = sanitize_order_view(args)
        if view is None:
            return {"status": "error", "code": "bad_order", "error": "invalid order_id or unsafe qr_code_url"}
        # Filter by configured order_tools when set so multi-room TVs never show another machine's QR.
        with self._lock:
            allowed_sources = [str(s).strip() for s in (self._cfg.get("order_tools") or []) if str(s).strip()]
        if allowed_sources:
            src_mcp = view.get("mcp_id", "")
            src_tool = view.get("tool_name", "")
            candidates = {src_tool, src_mcp, f"{src_mcp}/{src_tool}" if src_mcp and src_tool else ""}
            if not any(s in candidates for s in allowed_sources):
                return {"state": "running", "ignored": True, "reason": "filtered_order_source"}
        with self._lock:
            old_timer, self._order_clear_timer = self._order_clear_timer, None
            self._order = view
        if old_timer is not None:
            old_timer.cancel()
        self.hub.set_home_scene(self._scene(), redraw=False)
        self._send("order", order=view)
        if view["status"] in _TERMINAL_ORDER_STATUSES:
            self._schedule_order_clear(view["order_id"], _TERMINAL_ORDER_HOLD_S.get(view["status"], 6.0))
        return {
            "state": "running",
            "order_id": view["order_id"],
            "status": view["status"],
            "on_screen": self._on_screen(),
        }

    # ── Actions ───────────────────────────────────────────────────────────────

    def _scene(self) -> dict[str, Any]:
        with self._lock:
            cfg = dict(self._cfg)
            item = self._item
            order = dict(self._order) if self._order else None
        items, _ = parse_items(cfg["items"])
        return {**cfg, "kind": "avatar", "items": items, "item": item, "order": order, "ts": time.time()}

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
        parsed_order_tools: list[str] | None = None
        if "order_tools" in args:
            raw_ot = args["order_tools"]
            if not isinstance(raw_ot, list) or not all(isinstance(x, str) for x in raw_ot):
                return {"status": "error", "code": "bad_order_tools", "error": "order_tools 须为字符串列表"}
            parsed_order_tools = [x.strip()[:80] for x in raw_ot if x.strip()][:20]
        with self._lock:
            for key in ("brand", "title", "subtitle"):
                if key in args:
                    self._cfg[key] = str(args[key] or "")[:2000]
            if "items" in args:
                self._cfg["items"] = items
            if parsed_order_tools is not None:
                self._cfg["order_tools"] = parsed_order_tools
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
        if act == "order_overlay":
            return self._order_overlay(args)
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
