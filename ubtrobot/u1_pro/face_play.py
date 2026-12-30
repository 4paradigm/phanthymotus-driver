"""UBTECH U1 Pro facial expression arbiter for manual and x-hooks state playback.

Unlike LCD-screen robots that loop video files indefinitely, U1 Pro drives a
25-DOF physical bionic silicone face through discrete, finite-duration vendor
preset motions (`/robo/audio/call/play_action`) sharing the single `u1_action`
queue with `expression`, `head`, and native `tts`.

`U1FaceArbiter` keeps pure state and timing rules free of ROS 2 dependencies so
all arbitration, cooldown, delayed stage preemption, speech-end grace, and
manual-priority behaviors can be unit-tested offline with a deterministic clock
and scheduler. Backend RPCs (`play_auto` / `cancel_auto`) are strictly executed
outside `U1FaceArbiter._lock` so ROS subscription callbacks (`playback_state`)
never block behind synchronous service calls on the same callback group.
"""

from __future__ import annotations

from collections import deque
import math
import threading
import time
from typing import Any, Callable


HOOKS = (
    "on_kws_wakeup",
    "on_hearing",
    "on_thinking",
    "on_speaking",
    "on_error",
    "on_idle",
)
# Hooks during which VAD `on_hearing` must yield (matches AgiBot A3: the robot's
# own speech or active turn processing must not re-trigger listening faces).
BUSY_HOOKS = ("on_thinking", "on_speaking", "on_error")
STAGE_RANK = {
    "on_idle": 0,
    "on_hearing": 1,
    "on_kws_wakeup": 2,
    "on_thinking": 3,
    "on_speaking": 4,
    "on_error": 5,
}

OFF_CHOICE = "off"
# Expressive face + head choreography defaults for Shenzhen U1 Pro:
# pairing head cues (`tilt`, `nod`, `shake`) with large facial motions (`happy`,
# `thinking`) makes dialogue state transitions immediately visible on the physical
# robot instead of blending into the firmware's subtle breathing/blinking idle.
DEFAULT_EFFECTS: dict[str, str] = {
    "on_kws_wakeup": OFF_CHOICE,
    "on_hearing": "tilt",
    "on_thinking": "thinking",
    "on_speaking": "smile",
    "on_error": "shake",
    "on_idle": "happy",
}
# Fallbacks when a catalog exposes only facial presets (no head gestures).
DEFAULT_EFFECT_FALLBACKS: dict[str, tuple[str, ...]] = {
    "on_hearing": ("gaze",),
    "on_error": ("confused",),
    "on_idle": ("nod", "blink"),
}

# Measured preset durations / RPC latency on Shenzhen U1 Pro (10.120.26.242):
#   blink (A001) ~0.89 s, nod (A014) ~2.44 s, smile (A007) ~6.40 s,
#   thinking (A029) ~7.32 s, interrupt_action_audio round-trip ~0.61 s.
# - `DEFAULT_MIN_PREEMPT_SEC = 1.0`: set above the ~0.61 s interrupt latency so
#   a started servo preset ramps visibly before a higher-rank stage preempts it.
# Policy / estimated thresholds (not hardware-measured on U1 Pro):
# - `DEFAULT_COOLDOWN_SEC = 2.5`: engineering pacing policy to avoid repeatedly
#   re-driving the 25-DOF physical servos back-to-back.
# - `DEFAULT_MANUAL_HOLD_SEC = 10.0`: policy estimate borrowed from AgiBot A3's
#   documented ~10 s manual-priority window.
# - `DEFAULT_ERROR_HOLD_SEC = 3.0`: policy estimate covering one error
#   head-shake before resuming normal speaking/idle transitions.
# - `DEFAULT_SPEECH_END_GRACE_SEC = 0.4` & `DEFAULT_SPEAKING_BEAT_PAUSE_SEC = 0.3`:
#   policy pacing estimates (bridging inter-sentence TTS gaps and spacing
#   consecutive keepalive beats on the physical servos).
DEFAULT_COOLDOWN_SEC = 2.5
DEFAULT_MIN_PREEMPT_SEC = 1.0
DEFAULT_MANUAL_HOLD_SEC = 10.0
DEFAULT_ERROR_HOLD_SEC = 3.0
DEFAULT_SPEECH_END_GRACE_SEC = 0.4
DEFAULT_SPEAKING_KEEPALIVE = True
DEFAULT_SPEAKING_BEAT_PAUSE_SEC = 0.3
MAX_SPEAKING_BEATS = 20
SPEAKING_KEEPALIVE_CYCLE: tuple[str, ...] = ("laugh", "smile")
AUTO_STALE_TIMEOUT_SEC = 20.0
TURN_STAGE_TIMEOUT_SEC = 60.0
SPEECH_IDLE_FALLBACK_SEC = 15.0
SPEECH_MAX_NO_IDLE_SEC = 60.0
MAX_SPEECH_STREAM_RESCHEDULES = 150
MAX_SPEECH_FALLBACK_RESCHEDULES = 24

# High-level face + head mood combos orchestrated by `face_play.play`.
# Each combo pairs a visible facial expression with a complementary head cue
# (delegated through `ExpressionPlugin` + `HeadPlugin`) under a single ACP id.
MOOD_COMBOS: dict[str, tuple[tuple[str, ...], str]] = {
    "welcome": (("happy", "nod"), "欢迎/打招呼/自我介绍（开心+点头）"),
    "agree": (("nod", "smile"), "赞同/确认/收到/好的（点头+微笑）"),
    "cheerful": (("laugh", "nod"), "幽默/夸赞/庆祝好消息（大笑+点头）"),
    "amazed": (("surprised", "look_up"), "惊叹/意外发现（惊讶+抬头）"),
    "apologize": (("shake", "sad"), "抱歉/遗憾/无法完成/安慰（摇头+难过）"),
    "puzzled": (("tilt", "confused"), "疑惑/没听清/追问确认（歪头+困惑）"),
    "inspired": (("got_it", "nod"), "灵机一动/开始知识解答（想到了+点头）"),
    "farewell": (("blow_kiss", "nod"), "热情告别/感谢欢送（飞吻+点头）"),
}

COMBO_ALIASES: dict[str, str] = {
    "greeting": "welcome",
    "greet": "welcome",
    "hello": "welcome",
    "hi": "welcome",
    "欢迎": "welcome",
    "你好": "welcome",
    "打招呼": "welcome",
    "问候": "welcome",
    "ok": "agree",
    "yes": "agree",
    "confirm": "agree",
    "同意": "agree",
    "赞同": "agree",
    "好的": "agree",
    "没问题": "agree",
    "收到": "agree",
    "太棒了": "cheerful",
    "庆祝": "cheerful",
    "赞美": "cheerful",
    "真棒": "cheerful",
    "wow": "amazed",
    "惊叹": "amazed",
    "不可思议": "amazed",
    "真厉害": "amazed",
    "sorry": "apologize",
    "apology": "apologize",
    "apologetic": "apologize",
    "抱歉": "apologize",
    "对不起": "apologize",
    "不好意思帮不上": "apologize",
    "遗憾": "apologize",
    "疑惑": "puzzled",
    "没听清": "puzzled",
    "不确定": "puzzled",
    "不解": "puzzled",
    "灵感": "inspired",
    "灵机一动": "inspired",
    "讲解": "inspired",
    "解答": "inspired",
    "科普": "inspired",
    "明白了": "inspired",
    "bye": "farewell",
    "goodbye": "farewell",
    "再见": "farewell",
    "拜拜": "farewell",
    "告别": "farewell",
    "欢送": "farewell",
}

# Concise scene hints surfaced in `face_play.list` and tool descriptions so an LLM
# chooses visibly expressive U1 Pro presets during emotional turns.
EXPRESSION_GUIDES: dict[str, str] = {
    "happy": "欢迎/赞美/开心回答",
    "laugh": "讲笑话/逗趣/大笑",
    "surprised": "惊讶/惊叹/意外发现",
    "got_it": "灵机一动/恍然大悟/给出解答",
    "sad": "抱歉/遗憾/同情安慰",
    "shy": "被夸奖/害羞/谦虚",
    "affectionate": "亲切撒娇/卖萌互动",
    "silly_face": "俏皮互动/开玩笑",
    "blow_kiss": "热情告别/感谢互动",
    "confused": "疑惑/没听清/遇到异常",
    "frown": "严肃提醒/担忧",
    "angry": "严正拒绝/假装生气",
    "raise_eyebrow": "好奇/反问/引起注意",
    "gaze": "专注聆听/注视访客",
    "thinking": "思考推演",
    "smile": "温和微笑/礼貌回应",
    "good_night": "晚安/道别",
    "wake_up": "苏醒/开始接待",
    "sleepy": "困倦/休息",
    "anxious": "紧张/焦急",
    "afraid": "害怕/受惊",
    "contempt": "轻蔑/吐槽",
    "pout": "委屈/嘟嘴",
    "distracted": "发呆/走神",
    "blink": "自然眨眼/收尾",
    "close_eyes": "闭眼休息",
    "open_mouth": "张嘴惊叹",
    "nod": "点头肯定/赞同收尾",
    "shake": "摇头否定/抱歉纠错",
    "tilt": "歪头聆听/好奇思考",
    "look_up": "抬头惊叹/思考",
    "look_down": "低头害羞/遗憾",
}

# Semantic emotion intents (EN/ZH) mapped to canonical firmware expression names.
# Resolution still checks the live firmware `available` catalog and fails closed.
EMOTION_ALIASES: dict[str, str] = {
    "welcome": "happy",
    "greeting": "happy",
    "cheerful": "happy",
    "joy": "happy",
    "joyful": "happy",
    "delighted": "happy",
    "excited": "happy",
    "glad": "happy",
    "praise": "happy",
    "欢迎": "happy",
    "高兴": "happy",
    "愉快": "happy",
    "兴奋": "happy",
    "喜悦": "happy",
    "赞美": "happy",
    "funny": "laugh",
    "humor": "laugh",
    "humorous": "laugh",
    "joke": "laugh",
    "lol": "laugh",
    "haha": "laugh",
    "搞笑": "laugh",
    "哈哈": "laugh",
    "幽默": "laugh",
    "爆笑": "laugh",
    "wow": "surprised",
    "shock": "surprised",
    "shocked": "surprised",
    "amazed": "surprised",
    "astonished": "surprised",
    "震惊": "surprised",
    "惊叹": "surprised",
    "意外": "surprised",
    "吃惊": "surprised",
    "idea": "got_it",
    "eureka": "got_it",
    "aha": "got_it",
    "realized": "got_it",
    "insight": "got_it",
    "灵感": "got_it",
    "恍然大悟": "got_it",
    "明白了": "got_it",
    "懂了": "got_it",
    "sorry": "sad",
    "apology": "sad",
    "apologize": "sad",
    "apologetic": "sad",
    "regret": "sad",
    "sympathy": "sad",
    "empathy": "sad",
    "comfort": "sad",
    "抱歉": "sad",
    "对不起": "sad",
    "遗憾": "sad",
    "同情": "sad",
    "安慰": "sad",
    "委屈": "pout",
    "embarrassed": "shy",
    "blush": "shy",
    "modest": "shy",
    "不好意思": "shy",
    "谦虚": "shy",
    "脸红": "shy",
    "playful": "affectionate",
    "cute": "affectionate",
    "tease": "silly_face",
    "调皮": "silly_face",
    "俏皮": "silly_face",
    "卖萌": "affectionate",
    "可爱": "affectionate",
    "curious": "raise_eyebrow",
    "question": "confused",
    "puzzled": "confused",
    "unsure": "confused",
    "doubt": "confused",
    "疑惑": "confused",
    "不解": "confused",
    "好奇": "raise_eyebrow",
    "serious": "frown",
    "stern": "frown",
    "concern": "frown",
    "concerned": "frown",
    "严肃": "frown",
    "担忧": "frown",
    "mad": "angry",
    "upset": "angry",
    "愤怒": "angry",
    "气愤": "angry",
    "nervous": "anxious",
    "worried": "anxious",
    "worry": "anxious",
    "紧张": "anxious",
    "担心": "anxious",
    "scared": "afraid",
    "fear": "afraid",
    "terrified": "afraid",
    "害怕": "afraid",
    "tired": "sleepy",
    "drowsy": "sleepy",
    "困了": "sleepy",
    "疲惫": "sleepy",
    "bye": "good_night",
    "goodbye": "good_night",
    "goodnight": "good_night",
    "晚安": "good_night",
    "再见": "good_night",
    "礼貌": "smile",
    "微笑": "smile",
}

_PROMPT_GUIDE_ORDER: tuple[str, ...] = (
    "happy",
    "laugh",
    "surprised",
    "got_it",
    "sad",
    "shy",
    "affectionate",
    "silly_face",
    "confused",
    "frown",
    "angry",
    "good_night",
)


def resolve_expression_name(
    raw: Any,
    available: dict[str, tuple[str, str]],
) -> str | None:
    """Resolve a canonical expression key, Chinese catalog label, or emotion alias.

    Returns the canonical expression key only if it exists in *available*,
    failing closed (`None`) for unknown or firmware-unsupported motions.
    """
    if not isinstance(raw, str):
        return None
    cleaned = raw.strip().lower()
    if not cleaned:
        return None
    if cleaned in available:
        return cleaned

    for key, (_motion_id, label) in available.items():
        normalized_label = str(label).strip().lower()
        if cleaned == normalized_label:
            return key
        for part in normalized_label.split("/"):
            if part and cleaned == part.strip():
                return key

    aliased = EMOTION_ALIASES.get(cleaned)
    if aliased and aliased in available:
        return aliased
    return None


def available_mood_combos(
    available: dict[str, tuple[str, str]],
) -> dict[str, tuple[tuple[str, ...], str]]:
    """Return mood combos whose full step sequence is supported by *available*."""
    return {
        name: (steps, desc)
        for name, (steps, desc) in MOOD_COMBOS.items()
        if len(steps) >= 2 and all(step in available for step in steps)
    }


def resolve_play_steps(
    raw: Any,
    available: dict[str, tuple[str, str]],
) -> tuple[str, list[tuple[str, str, str]], str] | None:
    """Resolve a mood combo or single motion into ordered firmware playback steps.

    Returns ``(resolved_name, [(motion_key, motion_id, label), ...], description)``
    or ``None`` if no matching motion exists in *available*.
    """
    if not isinstance(raw, str):
        return None
    cleaned = raw.strip().lower()
    if not cleaned:
        return None

    # 1. Exact canonical single motion key takes precedence only if not a combo key;
    #    combo names (`welcome`, `agree`, ...) are disjoint from raw motion keys.
    combo_key = cleaned if cleaned in MOOD_COMBOS else COMBO_ALIASES.get(cleaned)
    if combo_key is not None:
        raw_steps, desc = MOOD_COMBOS[combo_key]
        resolved_steps = [
            (key, available[key][0], available[key][1])
            for key in raw_steps
            if key in available
        ]
        # Require the full combo sequence so what is accepted matches
        # `available_mood_combos`; partial catalogs fall through to single-motion
        # alias resolution with an accurate single-step name and label.
        if len(resolved_steps) == len(raw_steps):
            return combo_key, resolved_steps, desc

    single = resolve_expression_name(raw, available)
    if single is not None:
        motion_id, label = available[single]
        return single, [(single, motion_id, label)], EXPRESSION_GUIDES.get(single, label)
    return None


def build_emotion_prompt_guide(available: dict[str, tuple[str, str]]) -> str:
    """Build a concise LLM-facing scene-to-choreography cheatsheet for *available*."""
    combos = available_mood_combos(available)
    parts: list[str] = []
    if combos:
        combo_items = [
            f"{desc}→{name}" for name, (_steps, desc) in combos.items()
        ]
        parts.append("推荐面部+头部组合神态：" + "；".join(combo_items) + "。")
    expr_items = [
        f"{EXPRESSION_GUIDES[key]}→{key}"
        for key in _PROMPT_GUIDE_ORDER
        if key in available and key in EXPRESSION_GUIDES
    ]
    if expr_items:
        parts.append("常用单表情推荐：" + "，".join(expr_items) + "。")
    return " ".join(parts)


def _start_timer(delay: float, callback: Callable[[], None]) -> None:
    """Run *callback* on a daemon timer; swallow and log unexpected exceptions."""
    def fire() -> None:
        try:
            callback()
        except Exception as exc:
            print(f"[face_play] scheduled callback failed: {exc}", flush=True)

    timer = threading.Timer(max(0.0, float(delay)), fire)
    timer.daemon = True
    timer.start()


def _require_bool(value: Any, name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be a boolean")
    return value


def _require_float(value: Any, name: str, *, minimum: float, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number in [{minimum}, {maximum}]")
    numeric = float(value)
    if not minimum <= numeric <= maximum:
        raise ValueError(f"{name} must be within [{minimum}, {maximum}]")
    return numeric


def normalize_effect_choice(
    value: Any,
    hook: str,
    available: dict[str, tuple[str, str]],
    *,
    strict: bool,
) -> str | None:
    """Normalize one hook's configured expression name; return None when disabled."""
    if value is None:
        return None
    if not isinstance(value, str):
        raise ValueError(f"face_play {hook} expression must be a string")
    cleaned = value.strip().lower()
    if cleaned in ("", OFF_CHOICE, "none", "disabled"):
        return None
    if cleaned in available:
        return cleaned
    if strict:
        raise ValueError(f"face_play {hook} expression {value!r} is not in available catalog")
    return None


def _default_effect_for_hook(
    hook: str, available: dict[str, tuple[str, str]]
) -> str | None:
    primary = normalize_effect_choice(DEFAULT_EFFECTS.get(hook), hook, available, strict=False)
    if primary is not None:
        return primary
    for fallback in DEFAULT_EFFECT_FALLBACKS.get(hook, ()):
        choice = normalize_effect_choice(fallback, hook, available, strict=False)
        if choice is not None:
            return choice
    return None


def parse_face_play_config(
    raw: dict[str, Any] | None,
    available: dict[str, tuple[str, str]],
    *,
    base: dict[str, Any] | None = None,
    strict: bool = False,
) -> dict[str, Any]:
    """Validate and merge initial `config.yaml` or runtime Canvas `config` updates."""
    if raw is not None and not isinstance(raw, dict):
        raise ValueError("face_play config must be an object")
    source = dict(raw or {})
    current = dict(base) if base is not None else {
        "auto_enabled": False,
        "cooldown_sec": DEFAULT_COOLDOWN_SEC,
        "min_preempt_sec": DEFAULT_MIN_PREEMPT_SEC,
        "manual_hold_sec": DEFAULT_MANUAL_HOLD_SEC,
        "error_hold_sec": DEFAULT_ERROR_HOLD_SEC,
        "speech_end_grace_sec": DEFAULT_SPEECH_END_GRACE_SEC,
        "speaking_keepalive": DEFAULT_SPEAKING_KEEPALIVE,
        "speaking_beat_pause_sec": DEFAULT_SPEAKING_BEAT_PAUSE_SEC,
        "effects": {
            hook: _default_effect_for_hook(hook, available)
            for hook in HOOKS
        },
    }

    if "auto_enabled" in source:
        current["auto_enabled"] = _require_bool(source["auto_enabled"], "auto_enabled")
    if "speaking_keepalive" in source:
        current["speaking_keepalive"] = _require_bool(
            source["speaking_keepalive"], "speaking_keepalive"
        )
    if "speaking_beat_pause_sec" in source:
        current["speaking_beat_pause_sec"] = _require_float(
            source["speaking_beat_pause_sec"],
            "speaking_beat_pause_sec",
            minimum=0.3,
            maximum=10.0,
        )
    if "cooldown_sec" in source:
        current["cooldown_sec"] = _require_float(
            source["cooldown_sec"], "cooldown_sec", minimum=0.5, maximum=30.0
        )
    if "min_preempt_sec" in source:
        current["min_preempt_sec"] = _require_float(
            source["min_preempt_sec"], "min_preempt_sec", minimum=0.3, maximum=15.0
        )
    if "manual_hold_sec" in source:
        current["manual_hold_sec"] = _require_float(
            source["manual_hold_sec"], "manual_hold_sec", minimum=0.0, maximum=120.0
        )
    if "error_hold_sec" in source:
        current["error_hold_sec"] = _require_float(
            source["error_hold_sec"], "error_hold_sec", minimum=0.5, maximum=30.0
        )
    if "speech_end_grace_sec" in source:
        current["speech_end_grace_sec"] = _require_float(
            source["speech_end_grace_sec"], "speech_end_grace_sec", minimum=0.0, maximum=5.0
        )

    effects = dict(current["effects"])
    nested_effects = source.get("effects")
    if nested_effects is not None:
        if not isinstance(nested_effects, dict):
            raise ValueError("face_play effects must be a mapping of hook -> expression")
        for hook, expr in nested_effects.items():
            if hook not in HOOKS:
                raise ValueError(f"unknown face_play hook: {hook!r}")
            effects[hook] = normalize_effect_choice(expr, hook, available, strict=strict)

    # Canvas configSchema also exposes flat top-level fields (`on_thinking`, etc.).
    for hook in HOOKS:
        if hook in source:
            effects[hook] = normalize_effect_choice(source[hook], hook, available, strict=strict)

    current["effects"] = effects
    return current


class U1FaceArbiter:
    """Thread-safe state expression arbiter for U1 Pro's 25-DOF physical face.

    Key invariants:
    - Automatic `x-hooks` never move servos unless the card was explicitly started
      on the Canvas (`set_canvas_active(..., True)`).
    - Explicit manual calls (`face_play.play`, `expression.play`, `head.play`,
      or native `tts.speak`) always take priority: active manual actions are never
      interrupted, and routine automatic hooks yield for `manual_hold_sec` after
      manual expression or head motions (`on_error` still outranks `manual_hold_sec`
      so failure feedback is not suppressed once no manual action is actively
      executing).
    - Synchronous vendor RPCs (`play_auto`, `cancel_auto`) are never invoked while
      holding `self._lock`, preventing ROS callback-group deadlocks when playback
      completion events arrive concurrently with stage preemption.
    - Agent Core turn-end `on_idle` and perception TTS playback-end `on_idle` are
      tracked separately alongside live audio-stream activity (`is_speech_playing`),
      so an LLM turn finishing before TTS audio finishes never prematurely clears
      `speaking` or fires a mid-sentence closing blink.
    - Any injected `clock` must share the same monotonic timebase as the backend
      (`AudioPlugin` / `U1Nodes`), since `now` is compared against backend timestamps.
    """

    HOOKS = HOOKS
    BUSY_HOOKS = BUSY_HOOKS

    def __init__(
        self,
        backend: Any,
        available: dict[str, tuple[str, str]],
        config: dict[str, Any] | None = None,
        *,
        clock: Callable[[], float] = time.monotonic,
        schedule: Callable[[float, Callable[[], None]], None] | None = None,
    ):
        self.backend = backend
        self.available = dict(available)
        self._clock = clock
        self._schedule = schedule or _start_timer
        self._lock = threading.Lock()
        self._settings = parse_face_play_config(config, self.available, strict=False)
        self._user_configured = False
        self._requested_effects: dict[str, Any] = {}
        self._config_version = 0
        self._instances: set[str] = set()
        self.canvas_active = False

        self.showing: str | None = None
        self.showing_expression: str | None = None
        self.active_vendor_uuid: str | None = None
        self.active_action_id: str | None = None
        self._in_flight: dict[str, Any] | None = None
        self._finished_uuids: deque[str] = deque(maxlen=32)
        self._finished_action_ids: deque[str] = deque(maxlen=32)

        self._speaking = False
        self._speech_beats = 0
        self._turn_open = False
        self._speech_open = False
        self._turn_thinking_until = float("-inf")
        self._turn_had_face = False
        self._manual_until = float("-inf")
        self._error_until = float("-inf")
        self._last_hook_at: dict[str, float] = {}
        self._last_auto_at = float("-inf")
        self._last_auto_expression: str | None = None

        self._op_seq = 0
        self.speech_seq = 0
        self._turn_seq = 0
        self._speech_turn_seq = 0
        self.error_seq = 0
        self.pending_seq = 0
        self.skipped = 0
        self.triggered = 0
        self.last_skip_reason: str | None = None

    @property
    def speaking(self) -> bool:
        with self._lock:
            return self._speaking

    @property
    def config_version(self) -> int:
        return self._config_version

    def config_snapshot(self) -> dict[str, Any]:
        """Return current settings without mutating state or querying the backend."""
        with self._lock:
            return self._public_config_locked()

    def set_available(
        self,
        available: dict[str, tuple[str, str]],
        *,
        initial_config: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """Update available firmware expressions after a deferred catalog refresh."""
        with self._lock:
            self.available = dict(available)
            if not self._user_configured:
                self._settings = parse_face_play_config(
                    initial_config, self.available, strict=False
                )
            else:
                # Re-resolve untouched hooks from the fresh catalog defaults and
                # re-apply raw user-requested effect names so a Canvas config
                # restored before catalog refresh recovers automatically.
                base_effects = parse_face_play_config(
                    initial_config, self.available, strict=False
                )["effects"]
                merged_base = {**self._settings, "effects": base_effects}
                self._settings = parse_face_play_config(
                    {"effects": dict(self._requested_effects)},
                    self.available,
                    base=merged_base,
                    strict=False,
                )
            self._config_version += 1
            return self._public_config_locked()

    def configure(self, updates: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            # Degrade out-of-catalog effect names to `off` (`strict=False`) so
            # Canvas restore on a boot with a partial/empty firmware catalog
            # still applies `auto_enabled` and all valid settings instead of
            # rejecting the entire config call.
            self._settings = parse_face_play_config(
                updates, self.available, base=self._settings, strict=False
            )
            nested_effects = updates.get("effects")
            if isinstance(nested_effects, dict):
                for hook, expr in nested_effects.items():
                    if hook in HOOKS:
                        self._requested_effects[hook] = expr
            for hook in HOOKS:
                if hook in updates:
                    self._requested_effects[hook] = updates[hook]
            self._user_configured = True
            self._config_version += 1
            if not self._settings["auto_enabled"]:
                self._op_seq += 1
                self.pending_seq += 1
                self.speech_seq += 1
                self.error_seq += 1
                self._speaking = False
                self._turn_open = False
                self._speech_open = False
                self._turn_thinking_until = float("-inf")
                self._turn_had_face = False
                self._error_until = float("-inf")
            return self._public_config_locked()

    def note_auto_cancelled(self) -> None:
        """Clear active auto-expression state after backend cancellation succeeds."""
        with self._lock:
            self._in_flight = None
            if self.showing and self.showing != "manual":
                self.showing = None
                self.showing_expression = None
                self.active_vendor_uuid = None

    def set_canvas_active(self, active: bool, instance_id: str | None = None) -> bool:
        key = str(instance_id or "").strip() or "default"
        with self._lock:
            if active:
                self._instances.add(key)
            else:
                if instance_id:
                    self._instances.discard(key)
                else:
                    self._instances.clear()
            self.canvas_active = bool(self._instances)
            if not self.canvas_active:
                self._op_seq += 1
                self._in_flight = None
                self.pending_seq += 1
                self.speech_seq += 1
                self.error_seq += 1
                self._speaking = False
                self._turn_open = False
                self._speech_open = False
                self._turn_thinking_until = float("-inf")
                self._turn_had_face = False
                self._error_until = float("-inf")
                if self.showing and self.showing != "manual":
                    self.showing = None
                    self.showing_expression = None
                    self.active_vendor_uuid = None
            return self.canvas_active

    def prepare_manual_play(self) -> None:
        """Invalidate any in-flight or delayed automatic hook before manual queueing."""
        with self._lock:
            self._op_seq += 1
            self._in_flight = None
            self.pending_seq += 1

    def note_manual_play(
        self,
        expression_name: str,
        vendor_uuid: str | None = None,
        action_id: str | None = None,
    ) -> None:
        with self._lock:
            now = self._clock()
            self._op_seq += 1
            self._in_flight = None
            self.pending_seq += 1
            self.error_seq += 1
            self._turn_thinking_until = float("-inf")
            self._turn_had_face = False
            self._error_until = float("-inf")
            self._manual_until = now + self._settings["manual_hold_sec"]
            already_done = (
                (vendor_uuid and vendor_uuid in self._finished_uuids)
                or (action_id and action_id in self._finished_action_ids)
            )
            if already_done:
                self.showing = None
                self.showing_expression = None
                self.active_vendor_uuid = None
                self.active_action_id = None
            else:
                self.showing = "manual"
                self.showing_expression = expression_name
                self.active_vendor_uuid = vendor_uuid
                self.active_action_id = action_id

    def note_cancelled(self) -> None:
        with self._lock:
            self._op_seq += 1
            self._in_flight = None
            self.pending_seq += 1
            self.error_seq += 1
            self._turn_thinking_until = float("-inf")
            self._turn_had_face = False
            self._error_until = float("-inf")
            self.showing = None
            self.showing_expression = None
            self.active_vendor_uuid = None
            self.active_action_id = None

    def on_playback_finished(
        self,
        vendor_uuid: str | None,
        _success: bool = True,
        *,
        action_id: str | None = None,
    ) -> None:
        if not vendor_uuid and not action_id:
            return
        with self._lock:
            if vendor_uuid:
                self._finished_uuids.append(vendor_uuid)
            if action_id:
                self._finished_action_ids.append(action_id)
            matches_active = (
                (vendor_uuid and self.active_vendor_uuid == vendor_uuid)
                or (action_id and self.active_action_id == action_id)
            )
            was_speaking_auto = bool(matches_active and self.showing == "on_speaking")
            if matches_active:
                self.active_vendor_uuid = None
                self.active_action_id = None
                self.showing = None
                self.showing_expression = None
            if (
                _success
                and was_speaking_auto
                and self.canvas_active
                and self._settings["auto_enabled"]
                and self._settings["speaking_keepalive"]
                and self._speaking
                and self._speech_beats < MAX_SPEAKING_BEATS
            ):
                seq = self.speech_seq
                delay = self._settings["speaking_beat_pause_sec"]
                self._schedule(delay, lambda seq=seq: self._continue_speaking_beat(seq))

    def on_hook(self, hook: str) -> dict[str, Any]:
        if hook not in self.HOOKS:
            raise ValueError(f"face_play: unknown hook {hook!r}")
        with self._lock:
            plan = self._decide_on_hook_locked(hook)
        return self._execute_plan(plan)

    def release_after_speech(self, seq: int, _retries: int = 0) -> dict[str, Any]:
        with self._lock:
            if seq != self.speech_seq or not self._speaking:
                return self._skip_locked("speech_continued")
            now = self._clock()
            if self._is_backend_speaking(now) and _retries < MAX_SPEECH_STREAM_RESCHEDULES:
                retry_delay = max(
                    0.2,
                    self._settings["speech_end_grace_sec"] or DEFAULT_SPEECH_END_GRACE_SEC,
                )
                self._schedule(
                    retry_delay,
                    lambda seq=seq, r=_retries + 1: self.release_after_speech(seq, r),
                )
                return self._skip_locked("speech_still_playing")
            plan = self._decide_finish_speech_locked(seq)
        return self._execute_plan(plan)

    def info(self) -> dict[str, Any]:
        with self._lock:
            now = self._clock()
            self._sync_auto_state_locked(self.backend.active_auto(now))
            return {
                "canvas_active": self.canvas_active,
                "showing": self.showing,
                "showing_expression": self.showing_expression,
                "speaking": self._speaking,
                "manual_hold": self._in_manual_hold_locked(now),
                "error_hold": now < self._error_until,
                "triggered": self.triggered,
                "skipped": self.skipped,
                "last_skip_reason": self.last_skip_reason,
                "config": self._public_config_locked(),
            }

    # -- Scheduled callbacks (acquire `_lock` only for decision, never RPC) ----

    def _run_delayed_hook(self, seq: int, hook: str) -> dict[str, Any]:
        with self._lock:
            if seq != self.pending_seq or not self.canvas_active or not self._settings["auto_enabled"]:
                return self._skip_locked("superseded")
            plan = self._decide_apply_hook_locked(hook)
        return self._execute_plan(plan)

    def _error_expired(self, seq: int) -> dict[str, Any]:
        with self._lock:
            if seq != self.error_seq:
                return {"state": "skipped", "reason": "superseded"}
            self._error_until = float("-inf")
            if not self.canvas_active or not self._settings["auto_enabled"]:
                return {"state": "skipped", "reason": "inactive"}
            if self._speaking and self._settings["effects"].get("on_speaking"):
                plan = self._decide_apply_hook_locked("on_speaking")
            else:
                return {"state": "idle"}
        return self._execute_plan(plan)

    def _settled_thinking_timer(self, seq: int) -> dict[str, Any]:
        with self._lock:
            if seq != self.pending_seq or not self.canvas_active or not self._settings["auto_enabled"]:
                return self._skip_locked("superseded")
            now = self._clock()
            if (
                self._speaking
                or now < self._error_until
                or self.backend.is_manual_busy()
                or self._in_manual_hold_locked(now)
            ):
                return self._skip_locked("superseded")
            active_auto = self._effective_active_auto_locked(now)
            if active_auto is None or active_auto.get("hook") != "on_thinking":
                return self._skip_locked("already_idle")
            plan = self._decide_play_idle_if_configured_locked(now, preempt=True)
        return self._execute_plan(plan)

    def _continue_speaking_beat(self, seq: int) -> dict[str, Any]:
        """Keep long speech visibly alive by chaining rhythmic face/head beats."""
        with self._lock:
            if (
                seq != self.speech_seq
                or not self._speaking
                or not self.canvas_active
                or not self._settings["auto_enabled"]
                or not self._settings["speaking_keepalive"]
            ):
                return {"state": "skipped", "reason": "superseded"}
            if self._speech_beats >= MAX_SPEAKING_BEATS:
                return {"state": "skipped", "reason": "beat_limit"}
            now = self._clock()
            if (
                now < self._error_until
                or self.backend.is_manual_busy()
                or self._in_manual_hold_locked(now)
            ):
                return {"state": "skipped", "reason": "superseded"}
            if not self._is_backend_speaking(now):
                return {"state": "skipped", "reason": "speech_not_active"}
            if self._effective_active_auto_locked(now) is not None:
                return {"state": "skipped", "reason": "auto_action_active"}
            configured = self._settings["effects"].get("on_speaking")
            if not configured or configured not in self.available:
                return {"state": "skipped", "reason": "unconfigured"}
            if configured == DEFAULT_EFFECTS["on_speaking"]:
                candidates = [m for m in SPEAKING_KEEPALIVE_CYCLE if m in self.available] or [configured]
            else:
                candidates = [configured]
            beat_idx = max(0, self._speech_beats - 1)
            next_expr = candidates[beat_idx] if beat_idx < len(candidates) else candidates[-1]
            action_code, _label = self.available[next_expr]
            self._op_seq += 1
            op_seq = self._op_seq
            self._in_flight = {
                "op_seq": op_seq,
                "hook": "on_speaking",
                "expression": next_expr,
                "started_at": now,
            }
            plan = ("play_auto", op_seq, "on_speaking", next_expr, action_code, False, now)
        return self._execute_plan(plan)

    def _speech_idle_fallback(self, seq: int, _retries: int = 0) -> dict[str, Any]:
        """Self-heal `_speaking` if one of the paired `on_idle` hooks was dropped."""
        with self._lock:
            if seq != self.speech_seq or not self._speaking:
                return {"state": "skipped", "reason": "superseded"}
            now = self._clock()
            if self._is_backend_speaking(now) and _retries < MAX_SPEECH_FALLBACK_RESCHEDULES:
                self._schedule(
                    5.0,
                    lambda seq=seq, r=_retries + 1: self._speech_idle_fallback(seq, r),
                )
                return {"state": "skipped", "reason": "speech_still_playing"}
            plan = self._decide_finish_speech_locked(seq)
        return self._execute_plan(plan)

    # -- Lock-free plan executor (caller MUST NOT hold `self._lock`) -----------

    def _execute_plan(self, plan: tuple) -> dict[str, Any]:
        kind = plan[0]
        if kind == "return":
            return plan[1]
        if kind == "cancel_auto":
            expected_uuid = plan[2] if len(plan) > 2 else None
            outcome = self.backend.cancel_auto(expected_vendor_uuid=expected_uuid)
            if outcome.get("state") == "error":
                return outcome
            if outcome.get("state") == "busy":
                with self._lock:
                    return self._skip_locked(str(outcome.get("reason") or "rpc_busy"))
            with self._lock:
                if expected_uuid is None or self.active_vendor_uuid == expected_uuid:
                    self.showing = None
                    self.showing_expression = None
                    self.active_vendor_uuid = None
            return plan[1]
        if kind != "play_auto":
            raise AssertionError(f"unknown arbiter plan: {kind!r}")

        _, op_seq, hook, expr_name, action_code, preempt, now = plan
        outcome = self.backend.play_auto(
            expr_name,
            action_code,
            hook,
            preempt=preempt,
            abort_if=lambda: self._op_seq != op_seq,
        )
        orphan_uuid: str | None = None
        with self._lock:
            if self._in_flight and self._in_flight.get("op_seq") == op_seq:
                self._in_flight = None
            if not outcome.get("accepted"):
                return self._skip_locked(str(outcome.get("reason") or "rejected"))
            vendor_uuid = outcome.get("vendor_uuid")
            if (
                self._op_seq != op_seq
                or not self.canvas_active
                or not self._settings["auto_enabled"]
            ):
                if vendor_uuid and not self.backend.is_manual_busy():
                    orphan_uuid = vendor_uuid
                res = self._skip_locked("superseded")
            else:
                self._last_hook_at[hook] = now
                self._last_auto_at = now
                self._last_auto_expression = expr_name
                if hook == "on_speaking":
                    self._speech_beats += 1
                self._turn_had_face = hook != "on_idle"
                self.triggered += 1
                if vendor_uuid and vendor_uuid in self._finished_uuids:
                    self.showing = None
                    self.showing_expression = None
                    self.active_vendor_uuid = None
                else:
                    self.showing = hook
                    self.showing_expression = expr_name
                    self.active_vendor_uuid = vendor_uuid
                if hook == "on_error":
                    hold = self._settings["error_hold_sec"]
                    self._error_until = now + hold
                    self.error_seq += 1
                    seq = self.error_seq
                    self._schedule(hold, lambda seq=seq: self._error_expired(seq))
                res = {
                    "state": "playing",
                    "hook": hook,
                    "expression": expr_name,
                    "action_code": action_code,
                    "preempted": preempt,
                    "vendor_uuid": vendor_uuid,
                }
        if orphan_uuid is not None:
            self.backend.cancel_auto(expected_vendor_uuid=orphan_uuid)
        return res

    # -- Decision helpers (caller MUST hold `self._lock`) ----------------------

    def _public_config_locked(self) -> dict[str, Any]:
        return {
            "auto_enabled": self._settings["auto_enabled"],
            "cooldown_sec": self._settings["cooldown_sec"],
            "min_preempt_sec": self._settings["min_preempt_sec"],
            "manual_hold_sec": self._settings["manual_hold_sec"],
            "error_hold_sec": self._settings["error_hold_sec"],
            "speech_end_grace_sec": self._settings["speech_end_grace_sec"],
            "speaking_keepalive": self._settings["speaking_keepalive"],
            "speaking_beat_pause_sec": self._settings["speaking_beat_pause_sec"],
            "effects": {
                hook: (expr or OFF_CHOICE)
                for hook, expr in self._settings["effects"].items()
            },
        }

    def _is_backend_speaking(self, now: float) -> bool:
        checker = getattr(self.backend, "is_speech_playing", None)
        return bool(checker(now)) if callable(checker) else False

    def _sync_auto_state_locked(self, active_auto: dict[str, Any] | None) -> None:
        if self.showing not in (None, "manual") and active_auto is None and self._in_flight is None:
            self.showing = None
            self.showing_expression = None
            self.active_vendor_uuid = None

    def _effective_active_auto_locked(self, now: float) -> dict[str, Any] | None:
        active = self.backend.active_auto(now)
        self._sync_auto_state_locked(active)
        if active is not None:
            return active
        if self._in_flight is not None:
            return dict(self._in_flight)
        return None

    def _in_manual_hold_locked(self, now: float) -> bool:
        hold_sec = self._settings["manual_hold_sec"]
        if hold_sec <= 0:
            return False
        sibling_last = self.backend.last_manual_at()
        sibling_until = sibling_last + hold_sec if math.isfinite(sibling_last) else float("-inf")
        return now < max(self._manual_until, sibling_until)

    def _decide_on_hook_locked(self, hook: str) -> tuple:
        if not self.canvas_active:
            return ("return", self._skip_locked("card_not_started"))
        if not self._settings["auto_enabled"]:
            return ("return", self._skip_locked("auto_disabled"))

        now = self._clock()
        effects = self._settings["effects"]
        if hook == "on_thinking":
            self._turn_seq += 1
            self._turn_open = True
            if not self._speaking:
                self._speech_open = False
            self._turn_thinking_until = now + TURN_STAGE_TIMEOUT_SEC
        elif hook == "on_speaking":
            self._turn_thinking_until = float("-inf")
            was_speaking = self._speaking
            self.speech_seq += 1
            self._speech_turn_seq = self._turn_seq
            will_track = bool(effects.get("on_speaking") or effects.get("on_idle"))
            self._speaking = will_track
            self._speech_open = will_track
            if not was_speaking:
                self._speech_beats = 0
            if will_track:
                seq = self.speech_seq
                self._schedule(
                    SPEECH_MAX_NO_IDLE_SEC,
                    lambda seq=seq: self._speech_idle_fallback(seq),
                )

        if hook == "on_idle":
            self._turn_thinking_until = float("-inf")
            if self._speaking:
                if self._turn_open and (self._speech_open or self._is_backend_speaking(now)):
                    # Both an Agent Core turn and a TTS utterance were active; this
                    # first unmarked `on_idle` closes one producer while the other is
                    # still in flight (e.g. Core finished `_one_turn` while TTS keeps
                    # speaking, or TTS finished just before Core's `finally:`).
                    self._turn_open = False
                    seq = self.speech_seq
                    self._schedule(
                        SPEECH_IDLE_FALLBACK_SEC,
                        lambda seq=seq: self._speech_idle_fallback(seq),
                    )
                    return ("return", self._skip_locked("turn_end_while_speaking"))
                self._speech_open = False
                self._turn_open = False
                return self._schedule_or_finish_speech_locked(now)
            self._turn_open = False
            self._speech_open = False
            return self._decide_turn_end_locked()

        return self._decide_apply_hook_locked(hook)

    def _schedule_or_finish_speech_locked(self, now: float) -> tuple:
        seq = self.speech_seq
        grace = self._settings["speech_end_grace_sec"]
        if grace <= 0 and not self._is_backend_speaking(now):
            return self._decide_finish_speech_locked(seq)
        delay = grace if grace > 0 else DEFAULT_SPEECH_END_GRACE_SEC
        self._schedule(delay, lambda seq=seq: self.release_after_speech(seq))
        return ("return", {"state": "scheduled", "hook": "on_idle", "speech_seq": seq})

    def _decide_apply_hook_locked(self, hook: str) -> tuple:
        now = self._clock()
        expr_name = self._settings["effects"].get(hook)
        if not expr_name or expr_name not in self.available:
            return ("return", self._skip_locked("unconfigured"))

        if self.backend.is_manual_busy():
            return ("return", self._skip_locked("vendor_action_busy"))

        if hook != "on_error" and self._in_manual_hold_locked(now):
            return ("return", self._skip_locked("manual_hold"))

        if hook != "on_error" and now < self._error_until:
            return ("return", self._skip_locked("error_hold"))

        active_auto = self._effective_active_auto_locked(now)
        current_hook = active_auto.get("hook") if active_auto else None
        current_expr = active_auto.get("expression") if active_auto else None

        if hook == "on_hearing" and (
            self._speaking
            or now < self._turn_thinking_until
            or self.showing in self.BUSY_HOOKS
            or current_hook in self.BUSY_HOOKS
        ):
            return ("return", self._skip_locked("busy_state"))

        if active_auto is not None and current_expr == expr_name:
            return ("return", self._skip_locked("already_playing"))

        last_this_hook = self._last_hook_at.get(hook)
        if last_this_hook is not None and now - last_this_hook < self._settings["cooldown_sec"]:
            return ("return", self._skip_locked("cooldown"))

        preempt = False
        if active_auto is not None:
            new_rank = STAGE_RANK.get(hook, 0)
            # Once `error_hold_sec` has expired, a lingering `on_error` preset no
            # longer outranks `on_speaking` / `on_thinking` transitions.
            if current_hook == "on_error" and now >= self._error_until:
                old_rank = 0
            else:
                old_rank = STAGE_RANK.get(str(current_hook or ""), 0)
            if new_rank <= old_rank:
                return ("return", self._skip_locked("auto_action_active"))
            started_at = float(active_auto.get("started_at", now))
            elapsed = max(0.0, now - started_at)
            min_preempt = self._settings["min_preempt_sec"]
            if elapsed < min_preempt:
                self.pending_seq += 1
                seq = self.pending_seq
                delay = min_preempt - elapsed
                self._schedule(delay, lambda seq=seq, h=hook: self._run_delayed_hook(seq, h))
                return (
                    "return",
                    {
                        "state": "scheduled",
                        "hook": hook,
                        "expression": expr_name,
                        "delay_s": round(delay, 3),
                    },
                )
            preempt = True
        else:
            if hook in ("on_hearing", "on_idle") and (
                now - self._last_auto_at < self._settings["cooldown_sec"]
            ):
                return ("return", self._skip_locked("cooldown"))

        action_code, _label = self.available[expr_name]
        self.pending_seq += 1
        self._op_seq += 1
        op_seq = self._op_seq
        self._in_flight = {
            "op_seq": op_seq,
            "hook": hook,
            "expression": expr_name,
            "started_at": now,
        }
        return ("play_auto", op_seq, hook, expr_name, action_code, preempt, now)

    def _decide_finish_speech_locked(self, seq: int) -> tuple:
        if seq != self.speech_seq:
            return ("return", self._skip_locked("speech_continued"))
        self._speaking = False
        self._speech_open = False
        if self._speech_turn_seq != self._turn_seq:
            return ("return", self._skip_locked("newer_turn"))
        self._turn_open = False
        self._turn_had_face = False
        if not self.canvas_active or not self._settings["auto_enabled"]:
            return ("return", self._skip_locked("inactive"))
        now = self._clock()
        if now < self._error_until:
            return ("return", self._skip_locked("error_hold"))
        if self.backend.is_manual_busy() or self._in_manual_hold_locked(now):
            return ("return", self._skip_locked("manual_hold"))
        # Cancel any not-yet-fired delayed `on_speaking` transition if speech already ended.
        self.pending_seq += 1
        active_auto = self._effective_active_auto_locked(now)
        if active_auto is not None:
            if active_auto.get("hook") == "on_speaking":
                return ("return", self._skip_locked("let_speaking_finish"))
            if active_auto.get("hook") == "on_thinking":
                return self._decide_settle_thinking_on_idle_locked(now, active_auto)
            return ("return", self._skip_locked("auto_action_active"))
        return self._decide_play_idle_if_configured_locked(now, preempt=False)

    def _decide_turn_end_locked(self) -> tuple:
        now = self._clock()
        if now < self._error_until:
            return ("return", self._skip_locked("error_hold"))
        if self.backend.is_manual_busy() or self._in_manual_hold_locked(now):
            self._turn_had_face = False
            return ("return", self._skip_locked("manual_hold"))
        self.pending_seq += 1
        active_auto = self._effective_active_auto_locked(now)
        if active_auto is not None:
            if active_auto.get("hook") == "on_thinking":
                self._turn_had_face = False
                return self._decide_settle_thinking_on_idle_locked(now, active_auto)
            return ("return", self._skip_locked("auto_action_active"))
        if not self._turn_had_face:
            return ("return", self._skip_locked("already_idle"))
        self._turn_had_face = False
        return self._decide_play_idle_if_configured_locked(now, preempt=False)

    def _decide_settle_thinking_on_idle_locked(
        self, now: float, active_auto: dict[str, Any]
    ) -> tuple:
        """End a lingering 7.3 s `thinking` animation when a non-speech or ultra-short turn ends."""
        started_at = float(active_auto.get("started_at", now))
        elapsed = max(0.0, now - started_at)
        min_preempt = self._settings["min_preempt_sec"]
        idle_expr = self._settings["effects"].get("on_idle")
        if idle_expr and idle_expr in self.available:
            if elapsed < min_preempt:
                self.pending_seq += 1
                seq = self.pending_seq
                delay = min_preempt - elapsed
                self._schedule(
                    delay,
                    lambda seq=seq: self._settled_thinking_timer(seq),
                )
                return (
                    "return",
                    {"state": "scheduled", "hook": "on_idle", "delay_s": round(delay, 3)},
                )
            return self._decide_play_idle_if_configured_locked(now, preempt=True)
        self._op_seq += 1
        self._in_flight = None
        return ("cancel_auto", {"state": "stopped", "hook": "on_idle"}, active_auto.get("vendor_uuid"))

    def _decide_play_idle_if_configured_locked(self, now: float, *, preempt: bool) -> tuple:
        expr_name = self._settings["effects"].get("on_idle")
        if not expr_name or expr_name not in self.available:
            return ("return", self._skip_locked("unconfigured"))
        last_idle = self._last_hook_at.get("on_idle")
        if last_idle is not None and now - last_idle < self._settings["cooldown_sec"]:
            return ("return", self._skip_locked("cooldown"))
        if (
            not preempt
            and expr_name == self._last_auto_expression
            and (now - self._last_auto_at) < self._settings["cooldown_sec"]
        ):
            return ("return", self._skip_locked("recent_same_motion"))
        action_code, _label = self.available[expr_name]
        self._op_seq += 1
        op_seq = self._op_seq
        self._in_flight = {
            "op_seq": op_seq,
            "hook": "on_idle",
            "expression": expr_name,
            "started_at": now,
        }
        return ("play_auto", op_seq, "on_idle", expr_name, action_code, preempt, now)

    def _skip_locked(self, reason: str) -> dict[str, Any]:
        self.skipped += 1
        self.last_skip_reason = reason
        return {"state": "skipped", "reason": reason}
