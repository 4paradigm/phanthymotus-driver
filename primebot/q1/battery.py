"""Q1 battery sensor card on the Motus DDS domain."""
import json
import time
from threading import Lock

from rclpy.node import Node
from std_msgs.msg import String

from common.vendor_runtime import action_schema, tool


class BatteryCard:
    PREFIX = "battery"

    def __init__(self, namespace, ros, link):
        self.topic = f"/{namespace}/{self.PREFIX}"
        self.output = [{"topic": self.topic, "format": "data/json"}]
        self.node = Node("primebot_q1_battery", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        ros.executor_core.add_node(self.node)
        self.lock = Lock()
        self.active = True
        # BMS samples arrive through the vendor link process (vendor_link.py);
        # this process stays on Core's domain only.
        self.link = link
        self.stopped = False
        self.tick_failed = False
        self.timer = None

    def get_tool(self):
        return tool(
            self.PREFIX,
            "sensor",
            "Live Q1 battery state of charge (SOC), voltage, current, power, temperature, "
            "remaining capacity, and cycle count",
            action_schema(
                {
                    "info": ([], "Get the card status, output topic, and latest battery reading"),
                    "start": ([], "Resume publishing battery readings"),
                    "stop": ([], "Pause publishing battery readings"),
                },
                {},
            ),
            topic_out=self.output,
        )

    def start(self):
        self.link.start()
        self.timer = self.node.create_timer(0.5, self.tick)

    def stop(self):
        with self.lock:
            if self.stopped:
                return
            self.stopped = True
            if self.timer:
                self.timer.cancel()
            self.node.destroy_node()
        self.link.close()

    def snapshot(self):
        latest = self.link.battery()
        if latest is None:
            return {"battery": {"state": "waiting"}}
        stamp, values = latest
        age = max(0, time.monotonic() - stamp)
        return {"battery": {"state": "live" if age <= 5 else "stale",
                            "age_s": round(age, 2), **values}}

    def tick(self):
        with self.lock:
            if self.stopped:
                return
            # A timer on the shared core executor: an exception here ends its spin
            # loop and stops every core topic of this driver.
            try:
                if self.active:
                    self.publisher.publish(String(data=json.dumps(self.snapshot(), ensure_ascii=False)))
                self.tick_failed = False
            except Exception as exc:
                if not self.tick_failed:
                    print(f"[q1] battery tick failed: {exc!r}", flush=True)
                self.tick_failed = True

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                self.active = True
            elif action == "stop":
                self.active = False
            elif action not in ("info", self.PREFIX):
                return None
            return {"state": "running" if self.active else "idle", "topic_out": self.output,
                    "data": self.snapshot()}
