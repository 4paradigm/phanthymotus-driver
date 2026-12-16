"""Read-only Hikvision ISAPI PTZ state sensor card for Lynx M20 Pro."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.ptz_isapi import (
    HikvisionPtzStatusClient,
    PtzConnectionConfig,
    ptz_config_schema,
)

DEFAULT_POLL_INTERVAL_S = 1.0
DEFAULT_STALE_AFTER_S = 3.0


def _validate_positive(raw: object, name: str, low: float, high: float) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"{name} must be a number in [{low}, {high}]")
    value = float(raw)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be a number in [{low}, {high}]")
    return value


class M20PtzStatePlugin:
    """Read-only sensor polling Hikvision ISAPI PTZ status without moving the gimbal."""

    PREFIX = "ptz_state"

    def __init__(
        self,
        nodes,
        config: dict[str, Any],
        namespace: str,
        *,
        client: HikvisionPtzStatusClient | None = None,
        monotonic=time.monotonic,
    ):
        section = dict(config.get("ptz") or {})
        section.update(config.get("ptz_state") or {})
        self._core = nodes.core
        prefix = f"/{namespace}" if namespace else ""
        self._output_topic = f"{prefix}/lynx_m20/{self.PREFIX}"
        self._poll_interval_s = _validate_positive(
            section.get("poll_interval_s", DEFAULT_POLL_INTERVAL_S),
            "poll_interval_s",
            0.2,
            30.0,
        )
        self._stale_after_s = _validate_positive(
            section.get("stale_after_s", DEFAULT_STALE_AFTER_S),
            "stale_after_s",
            0.5,
            60.0,
        )
        self._client = client or HikvisionPtzStatusClient(PtzConnectionConfig.from_config(section))
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._publisher = None
        self._state = "idle"
        self._closed = False
        self._generation = 0
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_sample: dict[str, Any] | None = None
        self._last_sample_at: float | None = None
        self._published_count = 0
        self._last_publish_error: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        definition = tool(
            self.PREFIX,
            "sensor",
            "山猫 M20 Pro 海康云台只读状态：读取水平/俯仰/变倍原始值与换算角度、运动状态和新鲜度，不移动云台",
            action_schema(
                {
                    "query": ([], "立即查询海康云台当前位置与状态"),
                    "info": ([], "查看云台状态卡配置与数据流状态"),
                    "start": ([], "启动画布定时轮询并发布云台状态"),
                    "stop": ([], "停止画布定时轮询发布"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )
        definition["configSchema"] = ptz_config_schema()
        return definition

    def prepare_publisher(self) -> None:
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def start(self) -> None:
        # Never open remote sockets during bundle startup; Canvas start or query drives reads.
        pass

    def stop(self) -> None:
        thread = self._stop_stream(close=True)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def _stop_stream(self, *, close: bool = False) -> threading.Thread | None:
        with self._lock:
            self._generation += 1
            if close:
                self._closed = True
            self._state = "idle"
            self._stop_event.set()
            thread = self._thread
            self._thread = None
            return thread

    def _poll_once(self) -> dict[str, Any]:
        sample = self._client.get_status()
        now = self._monotonic()
        with self._lock:
            self._last_sample = dict(sample)
            self._last_sample_at = now
        return {**sample, "sample_age_s": 0.0, "fresh": sample.get("state") == "ok"}

    def _cached_view(self, now: float) -> tuple[dict[str, Any], float | None]:
        with self._lock:
            sample = dict(self._last_sample) if self._last_sample is not None else None
            stamp = self._last_sample_at
        if sample is None or stamp is None:
            cfg = self._client.get_config()
            state = "waiting" if cfg.credentials_configured else "unconfigured"
            view: dict[str, Any] = {
                "state": state,
                "fresh": False,
                "age_s": None,
                "channel": cfg.channel,
                "azimuth_raw": None,
                "elevation_raw": None,
                "zoom_raw": None,
                "pan_deg": None,
                "tilt_deg": None,
                "zoom_x": None,
                "scale_verified": False,
                "tls_verified": cfg.tls_verified,
            }
            if state == "unconfigured":
                view["reason"] = "missing_credentials"
            return view, None
        age = max(0.0, round(now - stamp, 3))
        if sample.get("state") == "ok" and age >= self._stale_after_s:
            return {
                "state": "stale",
                "fresh": False,
                "age_s": age,
                "channel": sample.get("channel"),
                "azimuth_raw": None,
                "elevation_raw": None,
                "zoom_raw": None,
                "pan_deg": None,
                "tilt_deg": None,
                "zoom_x": None,
                "scale_verified": False,
                "tls_verified": sample.get("tls_verified"),
            }, age
        move = sample.get("move_status") if isinstance(sample.get("move_status"), dict) else {}
        view = {
            "state": sample.get("state", "invalid"),
            "fresh": sample.get("state") == "ok",
            "age_s": age,
            "channel": sample.get("channel"),
            "azimuth_raw": sample.get("azimuth_raw"),
            "elevation_raw": sample.get("elevation_raw"),
            "zoom_raw": sample.get("zoom_raw"),
            "pan_deg": sample.get("pan_deg"),
            "tilt_deg": sample.get("tilt_deg"),
            "zoom_x": sample.get("zoom_x"),
            "scale_verified": False,
            "tls_verified": sample.get("tls_verified"),
        }
        for axis in ("pan", "tilt", "zoom"):
            if axis in move:
                view[f"move_{axis}"] = move[axis]
        if "reason" in sample:
            view["reason"] = sample["reason"]
        if "http_status" in sample:
            view["http_status"] = sample["http_status"]
        return view, age

    def _publish_telemetry(self, generation: int) -> None:
        from std_msgs.msg import String

        view, _ = self._cached_view(self._monotonic())
        with self._lock:
            if self._closed or self._state != "running" or self._generation != generation:
                return
            publisher = self._publisher
        if publisher is None:
            return
        msg = String()
        msg.data = json.dumps(view, ensure_ascii=False, allow_nan=False)
        try:
            publisher.publish(msg)
        except Exception as exc:
            with self._lock:
                self._last_publish_error = type(exc).__name__
            return
        with self._lock:
            self._published_count += 1
            self._last_publish_error = None

    def _poll_loop(self, generation: int, stop_event: threading.Event) -> None:
        while not stop_event.is_set():
            with self._lock:
                if self._closed or self._state != "running" or self._generation != generation:
                    return
            self._poll_once()
            self._publish_telemetry(generation)
            if stop_event.wait(self._poll_interval_s):
                return

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "config":
            clean = {k: v for k, v in args.items() if not k.startswith("_")}
            summary = self._client.update_config(clean)
            with self._lock:
                self._last_sample = None
                self._last_sample_at = None
                card_state = "ready" if self._state == "idle" else self._state
            return {"state": card_state, "config": summary}
        if action == "query":
            return self._poll_once()
        if action == "info":
            view, age = self._cached_view(self._monotonic())
            with self._lock:
                card_state = "ready" if self._state == "idle" else self._state
                published = self._published_count
                publish_error = self._last_publish_error
            return {
                "state": card_state,
                "data_state": view["state"],
                "topic_out": self._topic_out(),
                "config": self._client.config_summary(),
                "sample_age_s": age,
                "poll_interval_s": self._poll_interval_s,
                "stale_after_s": self._stale_after_s,
                "published_messages": published,
                "last_publish_error": publish_error,
            }
        if action == "start":
            with self._lock:
                if self._closed:
                    return {"state": "idle"}
                if self._state != "running":
                    self._state = "running"
                    self._generation += 1
                    generation = self._generation
                    stop_event = threading.Event()
                    self._stop_event = stop_event
                    thread = threading.Thread(
                        target=self._poll_loop,
                        args=(generation, stop_event),
                        daemon=True,
                        name="m20-ptz-state",
                    )
                    self._thread = thread
                    thread.start()
                return {"state": self._state, "topic_out": self._topic_out()}
        if action == "stop":
            thread = self._stop_stream(close=False)
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=1.0)
            return {"state": "idle"}
        raise ValueError(f"Unsupported ptz_state action: {action}")
