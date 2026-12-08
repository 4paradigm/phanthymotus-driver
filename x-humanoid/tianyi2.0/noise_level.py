"""天轶 2.0 Pro 环境音量测量卡（noise_level）。

订阅外部麦克风（ext_mic）发布的 PCM S16LE/16 kHz 单声道音频，计算单帧与
3.2 秒滚动窗口的音量，统一归一化到 0-100，并给出分贝值，供上层噪音提醒
skill 判断是否超标。本身不发声、不发通知，只负责把“环境有多吵”变成可读数值。

口径与 S10 Pro 的 mic 卡片保持一致：单帧 32 ms（512 个采样），滚动窗口
100 帧（3.2 s），满量程 32768。
"""

from __future__ import annotations

import math
import threading
from collections import deque

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from common.vendor_runtime import action_schema, tool

AUDIO_FORMAT = "audio/pcm-16k"
FULL_SCALE = 32768.0
FRAME_SAMPLES = 512          # 32 ms @ 16 kHz
FRAME_MS = 32
WINDOW_FRAMES = 100          # 3.2 s 滚动窗口

_LOW_LAT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
    durability=DurabilityPolicy.VOLATILE,
)


class NoiseLevelPlugin:
    """环境音量测量插件（sensor）。"""

    PREFIX = "noise_level"

    def __init__(self, plugin_cfg, namespace, ros2):
        self._cfg = plugin_cfg
        self._namespace = namespace
        self._ros2 = ros2
        self._node = None
        self._subscription = None
        self._topic = ""
        self._lock = threading.Lock()
        self._frame_peak = 0
        self._frame_rms = 0.0
        # 每帧存 (peak, 平方和, 采样数)，窗口内做合并 RMS
        self._window: deque = deque(maxlen=WINDOW_FRAMES)

    # ── 工具定义 ─────────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "start": (["input_topic"], "订阅上游麦克风 PCM 话题并开始测量音量。"),
                "stop": ([], "停止测量并释放订阅。"),
                "info": ([], "读取当前单帧与滚动窗口音量（归一化 0-100 及分贝）。"),
            },
            {
                "input_topic": {
                    "type": "string",
                    "description": "上游麦克风（ext_mic）的 PCM 话题，画布连接时自动填入。",
                },
            },
        )
        result = tool(
            self.PREFIX,
            "sensor",
            "环境音量测量：订阅麦克风 PCM，输出归一化音量（0-100）与分贝，用于噪音提醒。",
            schema,
        )
        result["topic_in"] = [
            {"format": AUDIO_FORMAT, "desc": "上游麦克风 PCM-16k 单声道音频"}
        ]
        return result

    # ── 生命周期 ─────────────────────────────────────────────────────────────

    def start(self) -> None:
        # 画布懒启动：需要先连好上游话题，真正的订阅在 dispatch("start") 建立。
        pass

    def stop(self) -> None:
        self._teardown()

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            topic = (args.get("input_topic") or "").strip()
            if not topic:
                topics = args.get("input_topics")
                if isinstance(topics, list) and topics:
                    topic = str(topics[0]).strip()
            if not topic.startswith("/"):
                return {
                    "state": "error",
                    "error": "缺少有效的 input_topic，请在画布上把 ext_mic 连到本卡片",
                }
            return self._setup(topic)
        if action == "stop":
            self._teardown()
            return {"state": "idle"}
        if action == "info":
            return self._read()
        return None

    # ── 订阅管理 ─────────────────────────────────────────────────────────────

    def _setup(self, topic: str) -> dict:
        with self._lock:
            if self._node is not None and self._topic == topic:
                return {"state": "running", "input_topic": topic}
            self._teardown_locked()
            from audio_msgs.msg import AudioChunk

            self._node = Node("tianyi2_noise_level", context=self._ros2.ctx_core)
            self._subscription = self._node.create_subscription(
                AudioChunk, topic, self._on_audio, _LOW_LAT_QOS)
            self._ros2.executor_core.add_node(self._node)
            self._topic = topic
            self._window.clear()
            self._frame_peak = 0
            self._frame_rms = 0.0
        print(f"[noise_level] subscribed {topic} on domain 42", flush=True)
        return {"state": "running", "input_topic": topic}

    def _teardown(self) -> None:
        with self._lock:
            self._teardown_locked()

    def _teardown_locked(self) -> None:
        if self._node is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
            except Exception:
                pass
        self._node = None
        self._subscription = None
        self._topic = ""

    # ── 音频回调与统计 ───────────────────────────────────────────────────────

    def _on_audio(self, msg) -> None:
        raw = bytes(msg.data)
        if len(raw) < 2:
            return
        # 用 float64 计算，避免 int16/int32 平方累加溢出。
        samples = np.frombuffer(raw, dtype="<i2").astype(np.float64)
        if samples.size == 0:
            return
        peak = int(np.max(np.abs(samples)))
        squares = float(np.sum(samples * samples))
        rms = math.sqrt(squares / samples.size)
        with self._lock:
            self._frame_peak = peak
            self._frame_rms = rms
            self._window.append((peak, squares, samples.size))

    def _read(self) -> dict:
        with self._lock:
            frame_peak = self._frame_peak
            frame_rms = self._frame_rms
            window = tuple(self._window)
            running = self._node is not None
            topic = self._topic

        window_samples = sum(item[2] for item in window)
        window_rms = (
            math.sqrt(sum(item[1] for item in window) / window_samples)
            if window_samples else 0.0
        )
        window_peak = max((item[0] for item in window), default=0)

        return {
            "state": "running" if running else "idle",
            "input_topic": topic,
            "pcm_peak": frame_peak,
            "pcm_rms": round(frame_rms, 2),
            "pcm_rms_window": round(window_rms, 2),
            "pcm_peak_window": window_peak,
            "level": _level(frame_rms),                 # 单帧归一化 0-100
            "level_window": _level(window_rms),         # 窗口归一化，推荐判断用
            "db": _db(frame_rms),
            "db_window": _db(window_rms),
            "window_ms": len(window) * FRAME_MS,
        }


def _level(rms: float) -> float:
    return round(min(100.0, rms / FULL_SCALE * 100.0), 2)


def _db(rms: float) -> float | None:
    if rms <= 0:
        return None
    return round(20.0 * math.log10(rms / FULL_SCALE), 2)
