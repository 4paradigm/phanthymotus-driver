"""Publish Q1's native voice-trigger DOA without recording or calibrating audio."""
import json
import os
import re
import time
from pathlib import Path
from threading import Lock

EVENT = re.compile(rb"(?:\[Wakeup\] type=\d+ doa=(\d+) beam=.*? trigger=voice\b|\[Wakeup\] custom wake: .*?\bdoa=(\d+), event_id=)")
LOG = Path("/run/q1-agent-log/agent.log")


def native_angle(line):
    match = EVENT.search(line)
    if match:
        value = int(match[1] or match[2])
        if 0 <= value < 360:
            return value
    return None


class DirectionCard:
    def __init__(self, config, namespace, ros):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        self.node = Node("primebot_q1_sound_direction", context=ros.ctx_core)
        self.output = [{"topic": f"/{namespace}/sound_side", "format": "data/json"}]
        self.message_type = String
        self.publisher = self.node.create_publisher(String, self.output[0]["topic"], qos_profile_sensor_data)
        self.lock = Lock()
        self.enabled = False
        self.file = None
        self.pending = b""
        self.last_event = None
        self.state = "idle"
        self.error = None
        self.last_emit = 0
        self.node.create_timer(0.2, self._tick)
        ros.executor_core.add_node(self.node)

    def _close(self):
        if self.file:
            self.file.close()
        self.file = None
        self.pending = b""
        self.last_event = None

    def start(self):
        with self.lock:
            self.enabled = True

    def stop(self):
        with self.lock:
            self.enabled = False
            self._close()
            self.state = "idle"
            self.error = None

    def _tick(self):
        with self.lock:
            if not self.enabled:
                return
            now = time.monotonic()
            angle = None
            try:
                stat = LOG.stat()
                if self.file is None or not os.path.samestat(stat, os.fstat(self.file.fileno())) or stat.st_size < self.file.tell():
                    self._close()
                    self.file = LOG.open("rb")
                    self.file.seek(0, os.SEEK_END)
                if stat.st_size - self.file.tell() > 262144:
                    # Drop stale backlog; it cannot describe the current source.
                    self.file.seek(0, os.SEEK_END)
                    self.pending = b""
                lines = (self.pending + self.file.read(262144)).split(b"\n")
                self.pending = lines.pop()[-8192:]
                for line in lines:
                    observed = native_angle(line)
                    if observed is not None:
                        angle = observed
                self.state, self.error = "running", None
            except OSError as exc:
                self._close()
                self.state, self.error = "unavailable", str(exc)
            if angle is not None:
                self.last_event = now, angle
            fresh = self.last_event is not None and now - self.last_event[0] < 2
            if angle is not None or now - self.last_emit >= 0.5:
                msg = self.message_type()
                msg.data = json.dumps({"state": "fresh" if fresh else ("no_event" if self.state == "running" else self.state),
                                       "native_doa_deg": self.last_event[1] if fresh else None})
                self.publisher.publish(msg)
                self.last_emit = now

    def get_tool(self):
        from common.vendor_runtime import tool
        return tool("sound_direction", "sensor", "Q1 原生语音唤醒声向角（度），无需标定。",
                    topic_out=self.output)

    def dispatch(self, action, args):
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        elif action not in ("info", "sound_direction"):
            return None
        with self.lock:
            return {"state": self.state, "error": self.error, "topic_out": self.output}
