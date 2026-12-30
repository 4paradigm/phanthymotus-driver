"""Read-only PrepALL telemetry for Agent Core. No ROS dependency for MCP snapshots."""

import json
import logging
import threading
import time


class JsonPublisher:
    def __init__(self, name, topic):
        from rclpy.context import Context
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message = String
        self.context = Context()
        self.context.init()  # ROS_DOMAIN_ID from the driver service
        self.node = None
        try:
            self.node = Node(f"prepall_{name}", context=self.context)
            self.publisher = self.node.create_publisher(String, topic, 1)
        except Exception:
            self.close()
            raise

    def publish(self, data):
        self.publisher.publish(self.message(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))

    def close(self):
        try:
            if self.node is not None:
                self.node.destroy_node()
        finally:
            self.context.shutdown()


class SensorStream:
    interval = 1.0

    def __init__(self, name, backend):
        self.name = name
        self.backend = backend
        self.topic = f"/mgiteach/prepall/{name}"
        self.lock = threading.RLock()
        self.read_lock = threading.Lock()
        self.cancel = None
        self.publisher = None

    def info(self):
        with self.lock:
            return {"state": "running" if self.publisher else "idle",
                    "mode": self.backend.mode,
                    "topic_out": [{"topic": self.topic, "format": "data/json"}]}

    def start(self):
        with self.lock:
            if self.publisher is None:
                try:
                    self.publisher = JsonPublisher(self.name, self.topic)
                    self.cancel = threading.Event()
                    threading.Thread(target=self._run, args=(self.cancel,), daemon=True,
                                     name=f"prepall-{self.name}").start()
                except Exception as exc:
                    self.stop()
                    logging.exception("Cannot start PrepALL stream %s", self.name)
                    return {"state": "error", "error": f"ROS 2 发布失败: {type(exc).__name__}",
                            "mode": self.backend.mode, "topic_out": []}
            return self.info()

    def stop(self):
        with self.lock:
            if self.publisher is not None:
                self.cancel.set()
                publisher, self.publisher = self.publisher, None
                publisher.close()

    def _run(self, cancel):
        while not cancel.is_set():
            if not self.backend.is_configured():
                cancel.wait(self.interval)
                continue
            started = time.monotonic()
            try:
                # A stop/restart may leave one HTTP request in flight. Never
                # overlap reads or forward a previous session's data.
                with self.read_lock:
                    if cancel.is_set():
                        return
                    client = self.backend.snapshot_client()
                    result = self.backend._read_sensor_snapshot(self.name, cancel, client)
                with self.lock:
                    if not cancel.is_set() and client is self.backend.snapshot_client():
                        self.publisher.publish({"sensor": self.name, "mode": self.backend.mode,
                                                "timestamp": time.time(), "result": result})
            except Exception:
                logging.exception("PrepALL sensor update failed: %s", self.name)
            cancel.wait(max(0.1, self.interval - (time.monotonic() - started)))
