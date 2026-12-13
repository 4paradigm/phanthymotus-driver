"""Canvas checks on existing M20 Core JSON topics. No robot-side subscriptions."""

from __future__ import annotations

import json
import threading
import time
from contextlib import ExitStack

from common.vendor_runtime import tool
from telemetry_metrics import METRICS


STALE_S = 5.0
SAMPLE_ERRORS = (KeyError, TypeError, ValueError, ArithmeticError, RecursionError, AttributeError)


class _Reading:
    """Independent state for a single, non-multi-instance processor."""

    def __init__(self, name, source, topic):
        self.name = name
        self.source = source
        self.compute, self.description = METRICS[source][name]
        self.output = topic.rsplit("/", 1)[0] + "/" + name
        self.history = {}
        self.publisher = None
        self.samples = self.invalid = self.failed = 0
        self.reset()

    def reset(self, error=None):
        self.history.clear()
        self.error = error
        self.result = self.last = None

    def port(self):
        return {"format": "data/json", "topic": self.output}

    def definition(self):
        schema = {"type": "object", "properties": {
            "action": {"type": "string", "enum": ["start", "stop", "info", "read", "configure"]},
            "instance_id": {"type": "string"},
            "input_topic": {"type": "string", "description": f"连接本机 {self.source} 的原始 JSON 输出"},
            "input_topics": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 1},
        }}
        return tool(self.name, "processor", self.description, schema,
                    topic_in=[{"format": "data/json", "desc": self.source}], topic_out=[self.port()])

    def info(self, topic, read=False):
        age = None if self.last is None else time.monotonic() - self.last
        active = self.publisher is not None
        status = ("idle" if not active else "error" if self.error else "waiting_for_data"
                  if age is None else "stale" if age > STALE_S else "fresh")
        info = {"state": "idle" if not active else "error" if self.error else "running",
                "active": active, "data_status": status, "source_topic": topic,
                "topic_out": [self.port()], "sample_count": self.samples,
                "invalid_sample_count": self.invalid, "publish_error_count": self.failed,
                "age_s": age, "last_error": self.error}
        if read:
            info["result"] = self.result if status == "fresh" else None
        return info

    def receive(self, sample, now, string_type):
        if self.last is not None and now - self.last > STALE_S:
            self.reset()
        try:
            if sample is None:
                raise ValueError("missing telemetry")
            result = self.compute(sample, self.history)
            out = string_type()
            out.data = json.dumps({"card": self.name, "source_card": self.source, "result": result},
                                  allow_nan=False, separators=(",", ":"))
        except SAMPLE_ERRORS:
            self.invalid += 1
            self.reset("invalid_" + self.source + "_sample")
            return
        try:
            self.publisher.publish(out)
        except Exception:
            self.failed += 1
            self.reset("output_publish_failed")
            return
        self.samples += 1
        self.last, self.result, self.error = now, result, None


class TelemetryChecks:
    """One subscription per connected source, with a publisher per running tool."""

    def __init__(self, core, source, topic):
        self.core, self.topic = core, topic
        self.cards = {name: _Reading(name, source, topic) for name in METRICS[source]}
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._subscription = None
        self._epoch = 0
        self._closed = False

    def get_tools(self):
        return [card.definition() for card in self.cards.values()]

    def start(self):
        """Only a wired Canvas start may allocate ROS resources."""

    def _begin(self, card):
        with self._lifecycle, self._lock:
            if self._closed:
                raise RuntimeError("telemetry checks closed")
            if card.publisher is not None:
                return card.info(self.topic)
            from std_msgs.msg import String

            pub = self.core.create_publisher(String, card.output, 5)
            if self._subscription is None:
                self._epoch += 1
                epoch = self._epoch
                try:
                    self._subscription = self.core.create_subscription(
                        String, self.topic, lambda msg: self._receive(epoch, msg, String), 10)
                except BaseException:
                    self.core.destroy_publisher(pub)
                    raise
            card.publisher = pub
            card.samples = card.invalid = card.failed = 0
            return card.info(self.topic)

    def _receive(self, epoch, message, string_type):
        with self._lock:
            if self._subscription is None or epoch != self._epoch:
                return
            now = time.monotonic()
            try:
                if not isinstance(message.data, str) or len(message.data) > 65536:
                    raise ValueError("invalid telemetry payload")
                sample = json.loads(message.data)
                if not isinstance(sample, dict):
                    sample = None
            except SAMPLE_ERRORS:
                sample = None
            for card in self.cards.values():
                if card.publisher is not None:
                    card.receive(sample, now, string_type)

    def _end(self, selected=None):
        # Invalidate callbacks under the lock, then let ROS drain without it.
        with self._lifecycle, ExitStack() as cleanup:
            with self._lock:
                if selected is None:
                    self._closed = True
                for card in self.cards.values():
                    if card.publisher is not None and (selected is None or selected is card):
                        cleanup.callback(self.core.destroy_publisher, card.publisher)
                        card.publisher = None
                        card.reset()
                if self._subscription is not None and not any(
                        c.publisher is not None for c in self.cards.values()):
                    self._epoch += 1
                    cleanup.callback(self.core.destroy_subscription, self._subscription)
                    self._subscription = None
                if selected is not None:
                    return selected.info(self.topic)

    def stop(self):
        self._end()

    def dispatch(self, action, args):
        card = self.cards[args["_tool_name"]]
        if action == "stop":
            return self._end(card)
        if action not in ("start", "info", "read", "configure", card.name):
            raise ValueError("unsupported telemetry action")
        single, many = "input_topic" in args, "input_topics" in args
        if action == "start" or many or (single and args["input_topic"] != ""):
            if (not (single or many) or (single and args["input_topic"] != self.topic)
                    or (many and args["input_topics"] != [self.topic])):
                raise ValueError(f"connect exactly one {card.source} input from {self.topic}")
        if action == "start":
            return self._begin(card)
        with self._lock:
            return card.info(self.topic, read=action in ("read", card.name))
