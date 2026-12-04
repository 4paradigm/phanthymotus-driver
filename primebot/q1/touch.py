"""Publish Q1 vendor head clicks and independently observed contact cycles."""
import json
import time
from threading import Lock

from rclpy.node import Node
from std_msgs.msg import String

from common.vendor_runtime import action_schema, tool


NO_RELEASE_INPUT = "缺少头部松手输入。Q1 原厂触摸话题仅上报单击，无法按松手计数。"


class TouchCard:
    PREFIX = "touch"

    def __init__(self, namespace, ros, contact_topic=None):
        self.topic = f"/{namespace}/touch"
        self.raw_topic = f"{self.topic}/raw"
        self.contact_topic = contact_topic
        self.output = [{"topic": name, "format": "data/json"} for name in (self.topic, self.raw_topic)]
        self.node = Node("primebot_q1_touch", context=ros.ctx_core, start_parameter_services=False)
        self.publisher = self.node.create_publisher(String, self.topic, 10)
        self.raw_publisher = self.node.create_publisher(String, self.raw_topic, 10)
        self.lock = Lock()
        self.active_since = None
        self.reader_error = None
        self.raw_error = None
        self.closed = False
        self.count = 0
        self.last_event = None
        self.raw_count = 0
        self.last_raw_event = None

    def get_tool(self):
        description = ("头部从接触到松开时计一次。"
                       if self.contact_topic else NO_RELEASE_INPUT)
        return tool(self.PREFIX, "sensor", f"启元 Q1 原始头部单击可在 {self.raw_topic} 查看。{description}",
                    action_schema({"info": ([], "查看话题及最近发布的事件"),
                                   "start": ([], "开始接收新触摸"),
                                   "stop": ([], "暂停触摸输出")}, {}),
                    topic_out=self.output)

    def start(self):
        self.dispatch("start", {})

    def stop(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                self.active_since = None
                self.node.destroy_node()

    def reader_closed(self, error=None, stream=None):
        with self.lock:
            if stream in (None, "cycle"):
                self.reader_error = error or "头部接触状态读取已中断"
            if stream in (None, "raw"):
                self.raw_error = error or "原始头部单击读取已中断"

    def receive(self, stream, stamp, values):
        if stream == "ready":
            with self.lock:
                self.raw_error = self.reader_error = None
        elif stamp is None:
            self.reader_closed(values, stream)
        elif stream == "raw":
            self.on_raw_event(stamp, values)
        elif stream == "cycle":
            self.on_event(stamp, values)

    def on_raw_event(self, received_at, values):
        with self.lock:
            if self.active_since is None or received_at < self.active_since or self.raw_error:
                return
            self.raw_publisher.publish(String(data=json.dumps({"touch_raw": values})))
            self.raw_count += 1
            self.last_raw_event = values

    def on_event(self, pressed_at, values):
        with self.lock:
            # Drop contacts that began before this start, including buffered reports.
            if (not self.contact_topic or self.active_since is None
                    or pressed_at < self.active_since or self.reader_error):
                return
            event = {"location": "head", "gesture": "touch_cycle", **values, "count": self.count + 1}
            self.publisher.publish(String(data=json.dumps({"touch": event})))
            self.count = event["count"]
            self.last_event = event

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                if not self.closed and self.active_since is None:
                    self.active_since = time.monotonic()
            elif action == "stop":
                self.active_since = None
            elif action not in ("info", self.PREFIX):
                return None

            state = "running" if self.active_since is not None else "idle"
            raw = {"state": state, "published_count": self.raw_count, "last_event": self.last_raw_event}
            if self.raw_error and not self.closed:
                raw.update(state="error", reason=self.raw_error)
            elif state == "running" and self.raw_count == 0:
                raw["state"] = "waiting"
            cycle = {"state": state}
            if not self.contact_topic:
                cycle.update(state="unavailable", reason=NO_RELEASE_INPUT)
            elif self.reader_error and not self.closed:
                cycle.update(state="error", reason=self.reader_error)
            data = {"published_count": self.count, "last_event": self.last_event, "raw": raw, "cycle": cycle}
            if "reason" in cycle:
                data["reason"] = cycle["reason"]  # Existing clients read the cycle reason here.
            return {"state": state, "topic_out": self.output, "data": data}
