"""Shared, explicitly started read-only sampling adapter for M20 Cards."""
import json
import math
import threading
import time

from common.vendor_runtime import action_schema, tool


def json_publisher(nodes, topic):
    # Register the Core lane before the DDS bridge starts, without sampling.
    from std_msgs.msg import String

    bridged = getattr(nodes, "core_bridge", None) is not None
    publisher = nodes.core.create_publisher(String, topic, 10, **({"drainable": True} if bridged else {}))

    def publish(sample):
        msg = String()
        msg.data = json.dumps(sample, ensure_ascii=False, allow_nan=False)
        publisher.publish(msg)

    if bridged:
        publish.fence = publisher.fence
    return publish


class QueryCard:
    def __init__(self, name, desc, cfg, query, *, namespace, nodes=None,
                 publish=None, stream_query=None, reset_stream=None, stream_format=None):
        self.name, self.desc, self.cfg, self.query = name, desc, cfg, query
        self.topic = f"/{namespace}/lynx_m20/{name}"
        self._publish = publish if publish is not None else json_publisher(nodes, self.topic)
        self._fence = getattr(self._publish, "fence", None)
        self._needs_drain = False
        self._stream_query = stream_query if stream_query is not None else query
        self._reset_stream = reset_stream
        self._stream_format = stream_format
        self._query_lock = threading.Lock()
        self._stream_lock = self._query_lock if stream_query is None else threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self.lock = threading.RLock()
        self._worker = None
        self._halt = None
        self._latest = None

    def get_tool(self):
        return tool(self.name, "sensor", self.desc, action_schema({
            "start": ([], "Start periodic sampling"),
            "stop": ([], "Stop periodic sampling"),
            "info": ([], "Read stream status and latest data"),
            "query": ([], "Query live data"),
        }, {}), topic_out=[{"topic": self.topic, "format": "data/json"}])

    def start(self):
        # DriverBundle.start_all initializes plugins; only MCP start samples.
        pass

    @staticmethod
    def _sample(collect, lock):
        with lock:
            try:
                data = collect()
                return {"state": "ready", "received_at": time.time(), **data}
            except (OSError, ValueError, RuntimeError, KeyError, TypeError):
                return {"state": "error", "available": False,
                        "received_at": time.time(), "error": "source unavailable or invalid response"}

    def _run(self, halt, period):
        deadline = time.monotonic()
        while not halt.is_set():
            sample = self._sample(self._stream_query, self._stream_lock)
            with self.lock:
                if halt.is_set():
                    break
                try:
                    self._needs_drain = self._fence is not None
                    self._publish(self._stream_format(sample) if self._stream_format else sample)
                    self._latest = sample
                except Exception:
                    self._latest = {"state": "error", "available": False,
                                    "received_at": time.time(), "error": "publish failed"}
            deadline += period
            now = time.monotonic()
            if deadline <= now:
                deadline = now + period
            halt.wait(max(0, deadline - now))

    def _running(self):
        return self._worker is not None and self._worker.is_alive() and not self._halt.is_set()

    def _open(self):
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "disabled"}
        with self._lifecycle_lock, self.lock:
            if self._needs_drain and not self._running():
                return {"state": "error", "error": "previous stream drain not confirmed; retry stop"}
            if self._running():
                return {"state": "running"}
            if self._worker is not None and self._worker.is_alive():
                return {"state": "error", "error": "previous stream still stopping"}
            try:
                frequency = float(self.cfg.get("frequency_hz", 1))
                if not math.isfinite(frequency) or not 0 < frequency <= 10:
                    raise ValueError()
            except (TypeError, ValueError):
                return {"state": "error", "error": "frequency_hz must be in (0, 10]"}
            if self._reset_stream is not None:
                self._reset_stream()
            self._latest = None
            self._halt = threading.Event()
            self._worker = threading.Thread(target=self._run, args=(self._halt, 1 / frequency),
                                            name=f"m20-{self.name}-stream", daemon=True)
            try:
                self._worker.start()
            except RuntimeError:
                self._worker = self._halt = None
                return {"state": "error", "error": "could not start sampling thread"}
            return {"state": "running"}

    def stop(self):
        with self._lifecycle_lock:
            with self.lock:
                worker = self._worker
                if worker is not None:
                    self._halt.set()
                self._latest = None
            if worker is not None:
                worker.join(timeout=3)
                if worker.is_alive():
                    return {"state": "error", "error": "stream still stopping"}
            if self._needs_drain:
                try:
                    self._fence()
                except (OSError, RuntimeError, TimeoutError):
                    return {"state": "error", "error": "stream drain not confirmed; retry stop"}
                self._needs_drain = False
            with self.lock:
                self._worker = None
            return {"state": "idle"}

    def info(self):
        with self.lock:
            if self._needs_drain and not self._running():
                return {"state": "error", "available": False, "running": False,
                        "stream_state": "stop_unconfirmed",
                        "error": "stream drain not confirmed; retry stop",
                        "topic_out": self.get_tool()["topic_out"]}
            if self._running():
                sample = self._latest or {"state": "running", "available": False}
                return {**sample, "running": True, "stream_state": "running",
                        "topic_out": self.get_tool()["topic_out"]}
        # Preserve the original on-demand info payload when no stream is active.
        sample = self._sample(self.query, self._query_lock)
        with self.lock:
            running = self._running()
        return {**sample, "running": running, "stream_state": "running" if running else "idle",
                "topic_out": self.get_tool()["topic_out"]}

    def dispatch(self, action, args):
        if action == "stop":
            return self.stop()
        if self.cfg.get("enabled") is not True:
            return {"state": "error", "error": "disabled"}
        if action == "start":
            return self._open()
        if action == "info":
            return self.info()
        if action in ("query", self.name):
            return self._sample(self.query, self._query_lock)
        return None
