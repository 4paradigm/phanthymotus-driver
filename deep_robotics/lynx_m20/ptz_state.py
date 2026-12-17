"""Opt-in M20 Pro read-only Hikvision PTZ status sensor card."""

from __future__ import annotations

import http.client
import json
import math
import threading
import time
from typing import Any

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.hikvision_client import Client, local_name, parse_xml, positive_id

DEFAULT_FREQUENCY_HZ = 1.0
MAX_FREQUENCY_HZ = 10.0
DEFAULT_REQUEST_TIMEOUT_S = 1.5
MAX_REQUEST_TIMEOUT_S = 3.0
MAX_PTZ_RESPONSE_BYTES = 65536
SOURCE_NAME = "ISAPI PTZStatus"
_STATUS_FIELDS = ("azimuth", "elevation", "absoluteZoom")


def _positive_float(raw: object, name: str, *, upper: float) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"ptz_state.{name} must be a number in (0, {upper:g}]")
    value = float(raw)
    if not math.isfinite(value) or not 0.0 < value <= upper:
        raise ValueError(f"ptz_state.{name} must be a number in (0, {upper:g}]")
    return value


def parse_status(raw: bytes | bytearray | memoryview) -> dict[str, Any]:
    """Parse ISAPI PTZStatus XML; keep raw values without assuming unverified units."""
    if not isinstance(raw, (bytes, bytearray, memoryview)):
        raise ValueError("PTZ status payload must be bytes")
    root = parse_xml(bytes(raw), "PTZStatus")
    values: dict[str, float] = {}
    for node in root.iter():
        name = local_name(node.tag)
        if name in _STATUS_FIELDS:
            if name in values:
                raise ValueError("duplicate PTZ status field")
            if node.text is None or not node.text.strip():
                raise ValueError("missing PTZ status value")
            values[name] = float(node.text.strip())
    if set(values) != set(_STATUS_FIELDS) or not all(
        math.isfinite(val) for val in values.values()
    ):
        raise ValueError("incomplete or non-finite PTZ status")
    return {
        "raw_status": values,
        "pan_deg": None,
        "tilt_deg": None,
        "zoom_ratio": None,
        "moving": None,
        "preset_id": None,
        "units_verified": False,
        "source": SOURCE_NAME,
    }


def stream_sample(sample: dict[str, Any]) -> dict[str, Any]:
    """Expose flat scalar raw fields for Canvas JSON view without inventing physical units."""
    raw = sample.get("raw_status") if isinstance(sample.get("raw_status"), dict) else {}
    payload = {key: value for key, value in sample.items() if key != "topic_out"}
    payload["raw_azimuth"] = raw.get("azimuth")
    payload["raw_elevation"] = raw.get("elevation")
    payload["raw_absolute_zoom"] = raw.get("absoluteZoom")
    return payload


class PTZStatePlugin:
    """Read-only M20 Pro Hikvision PTZ position sensor with explicit stream lifecycle."""

    PREFIX = "ptz_state"

    def __init__(
        self,
        cfg: dict[str, Any] | None,
        client: Client | None = None,
        *,
        nodes=None,
        namespace: str = "lynx_m20",
        publish=None,
        monotonic=time.monotonic,
        wall_time=time.time,
        stop_timeout_s: float | None = None,
    ):
        if cfg is not None and not isinstance(cfg, dict):
            raise ValueError("ptz_state config must be a mapping")
        self.cfg = dict(cfg or {})
        self.frequency_hz = _positive_float(
            self.cfg.get("frequency_hz", DEFAULT_FREQUENCY_HZ),
            "frequency_hz",
            upper=MAX_FREQUENCY_HZ,
        )
        self.request_timeout_s = _positive_float(
            self.cfg.get("request_timeout_s", DEFAULT_REQUEST_TIMEOUT_S),
            "request_timeout_s",
            upper=MAX_REQUEST_TIMEOUT_S,
        )
        self._stop_timeout_s = (
            _positive_float(stop_timeout_s, "stop_timeout_s", upper=10.0)
            if stop_timeout_s is not None
            else min(max(self.request_timeout_s + 1.0, 2.5), 4.0)
        )
        self.client = client if client is not None else Client(self.cfg)
        self._core = getattr(nodes, "core", None) if nodes is not None else None
        ns_clean = namespace.strip("/") if isinstance(namespace, str) else ""
        prefix = f"/{ns_clean}" if ns_clean else ""
        self.topic = f"{prefix}/lynx_m20/{self.PREFIX}"
        self._publish_fn = publish
        self._publisher = None
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._lock = threading.RLock()
        self._io_lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._worker: threading.Thread | None = None
        self._halt: threading.Event | None = None
        self._stopping = False
        self._stop_unconfirmed = False
        self._closed = False
        self._latest: dict[str, Any] | None = None
        self._published_count = 0
        self._last_publish_error: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self.topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        return tool(
            self.PREFIX,
            "sensor",
            "Read-only M20 Pro Hikvision PTZ status; exposes device-native azimuth/elevation/absoluteZoom until units are verified",
            action_schema(
                {
                    "start": ([], "Start periodic read-only PTZ status sampling"),
                    "stop": ([], "Stop periodic PTZ status sampling"),
                    "info": ([], "Read PTZ status stream state and latest cached sample without polling while idle"),
                    "query": ([], "Query live read-only PTZ status over ISAPI"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        if self._publish_fn is not None or self._publisher is not None:
            return
        if self._core is None:
            raise RuntimeError("nodes.core is required to prepare ptz_state publisher")
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self.topic, 10)

    def start(self) -> None:
        # DriverBundle.start_all() initializes plugins without polling remote hardware.
        pass

    def stop(self) -> dict[str, Any]:
        """Bundle shutdown hook: stop the local worker without touching shared CoreBridge."""
        return self._stop_stream(close=True)

    def _unavailable_sample(self, error: str = "source unavailable or invalid") -> dict[str, Any]:
        return {
            "state": "error",
            "data_status": "unavailable",
            "available": False,
            "received_at_ms": int(self._wall_time() * 1000),
            "raw_status": None,
            "pan_deg": None,
            "tilt_deg": None,
            "zoom_ratio": None,
            "moving": None,
            "preset_id": None,
            "units_verified": False,
            "source": SOURCE_NAME,
            "error": error,
        }

    def _read_status(self) -> dict[str, Any]:
        with self._io_lock:
            try:
                ch = positive_id(self.cfg.get("channel_id"))
                raw = self.client.request(
                    f"/ISAPI/PTZCtrl/channels/{ch}/status",
                    method="GET",
                    max_bytes=MAX_PTZ_RESPONSE_BYTES,
                    timeout=self.request_timeout_s,
                )
                sample = parse_status(raw)
                return {
                    "state": "ready",
                    "data_status": "fresh",
                    "available": True,
                    "received_at_ms": int(self._wall_time() * 1000),
                    **sample,
                }
            except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError, RuntimeError):
                return self._unavailable_sample()

    def _publish_payload(self, payload: dict[str, Any]) -> None:
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        if self._publish_fn is not None:
            self._publish_fn(payload)
            return
        if self._publisher is None:
            raise RuntimeError("ptz_state publisher not prepared")
        from std_msgs.msg import String

        msg = String()
        msg.data = encoded
        self._publisher.publish(msg)

    def _is_running_unlocked(self) -> bool:
        return (
            self._worker is not None
            and self._worker.is_alive()
            and self._halt is not None
            and not self._halt.is_set()
            and not self._stopping
        )

    def _run(self, halt: threading.Event, period: float) -> None:
        deadline = self._monotonic()
        while not halt.is_set():
            sample = self._read_status()
            with self._lock:
                if halt.is_set() or self._stopping or self._closed:
                    break
                payload = stream_sample(sample)
                try:
                    self._publish_payload(payload)
                except Exception as exc:
                    self._last_publish_error = type(exc).__name__
                    self._latest = self._unavailable_sample("publish failed")
                else:
                    self._last_publish_error = None
                    self._published_count += 1
                    self._latest = sample
            deadline += period
            now = self._monotonic()
            if deadline <= now:
                deadline = now + period
            halt.wait(max(0.0, deadline - now))

    def _start_stream(self) -> dict[str, Any]:
        with self._lifecycle_lock:
            with self._lock:
                if self._closed:
                    return {"state": "error", "error": "plugin closed"}
                if self._is_running_unlocked():
                    return {"state": "running", "topic_out": self._topic_out()}
                if self._worker is not None and self._worker.is_alive():
                    self._stop_unconfirmed = True
                    return {
                        "state": "error",
                        "stream_state": "stopping",
                        "stop_unconfirmed": True,
                        "error": "previous stream still stopping",
                    }
                if self._stop_unconfirmed:
                    return {
                        "state": "error",
                        "stream_state": "stopping",
                        "stop_unconfirmed": True,
                        "error": "previous stop unconfirmed; retry stop",
                    }
                try:
                    positive_id(self.cfg.get("channel_id"))
                except ValueError:
                    return {"state": "error", "error": "invalid channel_id"}
                if self._publish_fn is None and self._publisher is None:
                    return {"state": "error", "error": "publisher not prepared"}
                self._latest = None
                self._stopping = False
                self._last_publish_error = None
                halt = threading.Event()
                worker = threading.Thread(
                    target=self._run,
                    args=(halt, 1.0 / self.frequency_hz),
                    name=f"m20-{self.PREFIX}-stream",
                    daemon=True,
                )
                self._halt = halt
                self._worker = worker
                try:
                    worker.start()
                except RuntimeError:
                    self._worker = None
                    self._halt = None
                    return {"state": "error", "error": "could not start sampling thread"}
                return {"state": "running", "topic_out": self._topic_out()}

    def _stop_stream(self, *, close: bool = False) -> dict[str, Any]:
        with self._lifecycle_lock:
            with self._lock:
                if close:
                    self._closed = True
                worker = self._worker
                had_active_or_pending = worker is not None or self._stop_unconfirmed
                if self._halt is not None:
                    self._halt.set()
                if had_active_or_pending:
                    self._stopping = True
                publisher = self._publisher
            if worker is not None and worker is not threading.current_thread():
                worker.join(timeout=self._stop_timeout_s)
                if worker.is_alive():
                    with self._lock:
                        self._stop_unconfirmed = True
                    return {
                        "state": "error",
                        "stream_state": "stopping",
                        "stop_unconfirmed": True,
                        "error": "stream still stopping",
                    }
            if had_active_or_pending and publisher is not None:
                fence = getattr(publisher, "fence", None)
                if callable(fence):
                    try:
                        fence()
                    except (TimeoutError, RuntimeError, OSError):
                        with self._lock:
                            self._worker = None
                            self._halt = None
                            self._stop_unconfirmed = True
                        return {
                            "state": "error",
                            "stream_state": "stopping",
                            "stop_unconfirmed": True,
                            "error": "core publisher drain unconfirmed",
                        }
            with self._lock:
                self._worker = None
                self._halt = None
                self._latest = None
                self._stopping = False
                self._stop_unconfirmed = False
            return {"state": "idle"}

    def info(self) -> dict[str, Any]:
        """Passive status read; never polls the remote device while idle or stopping."""
        with self._lock:
            worker_alive = self._worker is not None and self._worker.is_alive()
            if self._stop_unconfirmed or self._stopping or (
                worker_alive and (self._halt is None or self._halt.is_set())
            ):
                return {
                    "state": "error",
                    "stream_state": "stopping",
                    "running": worker_alive,
                    "available": False,
                    "stop_unconfirmed": True,
                    "latest": None,
                    "topic_out": self._topic_out(),
                    "published_messages": self._published_count,
                    "last_publish_error": self._last_publish_error,
                }
            if self._is_running_unlocked():
                if self._latest is not None:
                    base = dict(self._latest)
                    if isinstance(base.get("raw_status"), dict):
                        base["raw_status"] = dict(base["raw_status"])
                else:
                    base = {"available": False, "data_status": "waiting"}
                return {
                    **base,
                    "state": "running",
                    "stream_state": "running",
                    "running": True,
                    "stop_unconfirmed": False,
                    "topic_out": self._topic_out(),
                    "published_messages": self._published_count,
                    "last_publish_error": self._last_publish_error,
                }
            if self._closed:
                return {
                    "state": "closed",
                    "stream_state": "closed",
                    "running": False,
                    "available": False,
                    "stop_unconfirmed": False,
                    "latest": None,
                    "topic_out": self._topic_out(),
                    "published_messages": self._published_count,
                    "last_publish_error": self._last_publish_error,
                }
            return {
                "state": "ready",
                "stream_state": "idle",
                "running": False,
                "available": False,
                "stop_unconfirmed": False,
                "latest": None,
                "topic_out": self._topic_out(),
                "published_messages": self._published_count,
                "last_publish_error": self._last_publish_error,
            }

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "stop":
            return self._stop_stream(close=False)
        if action not in ("start", "info", "query", self.PREFIX):
            raise ValueError(f"Unsupported ptz_state action: {action}")
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "disabled"}
        if action == "start":
            return self._start_stream()
        if action == "info":
            return self.info()
        with self._lock:
            if self._closed:
                return {"state": "error", "error": "plugin closed"}
        return self._read_status()
