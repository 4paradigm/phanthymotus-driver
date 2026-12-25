"""Read-only iNex emergency-stop telemetry."""

import json
import os
import threading
import time
from contextlib import ExitStack

from common.vendor_runtime import tool
from .feedback import StreamFeedbackClient


SOURCE_TOPIC = "safety/estop_status"
POWER_TOPIC = "robot/system_status"
UPTIME_REQUEST_ID = 1
UPTIME_POLL_S = 10
# iNex 1.0.9 EstopDetector reports the software request in bit 0 and
# hardware E-stop signals in bits 1–2. Other bits include controller faults.
SOFTWARE_ESTOP_MASK = 0x01
HARDWARE_ESTOP_MASK = 0x06


def _params(message, topic):
    if not isinstance(message, dict):
        raise ValueError("expected a JSON object")
    if message.get("method") != topic:
        return None
    data = message.get("params")
    if not isinstance(data, dict):
        raise ValueError(f"invalid iNex {topic} payload")
    return data


def parse_estop(message):
    data = _params(message, SOURCE_TOPIC)
    if data is None:
        return None
    active = data.get("estop_active")
    if type(active) not in (int, bool) or active not in (0, 1):
        raise ValueError("invalid iNex estop_active")
    mask = data.get("source_mask")
    valid_mask = type(mask) is int and 0 <= mask <= 0xFFFFFFFF
    return {
        "estop_active": bool(active),
        "is_estop": bool(mask & HARDWARE_ESTOP_MASK) if valid_mask else None,
        "is_remote_estop": bool(mask & SOFTWARE_ESTOP_MASK) if valid_mask else None,
    }


def parse_power(message):
    data = _params(message, POWER_TOPIC)
    if data is None:
        return None
    mask = data.get("powered_mask")
    if type(mask) is not int or not 0 <= mask <= 0xFFFFFFFF:
        raise ValueError("invalid iNex powered_mask")
    # The HMI uses bits 0–3 for the left arm, right arm, body, and head.
    return bool(mask & 0x0F)


def parse_uptime(message):
    if not isinstance(message, dict) or "id" not in message:
        return None
    if type(message["id"]) is not int:
        raise ValueError("invalid iNex uptime reply id")
    if message["id"] != UPTIME_REQUEST_ID:
        return None
    result = message.get("result")
    uptime = result.get("system_uptime_s") if isinstance(result, dict) else None
    if type(uptime) is not int or uptime < 0:
        raise ValueError("invalid iNex system uptime")
    return uptime


class HeliosEstop:
    PREFIX = "estop"

    def __init__(self, config, namespace="rokae_helios", ros2=None, *, clients=None):
        self._connection = {
            "connect_timeout_s": config.get("connect_timeout_s", 3),
            "reconnect_delay_s": config.get("reconnect_delay_s", 1),
        }
        self._stale_timeout = config.get("estop_stale_timeout_s", 1.0)
        self._ros2 = ros2
        self._lock = threading.RLock()
        self._lifecycle = threading.Lock()
        self._pending_stop = ()
        self._running = False
        self._node = None
        self._publisher = None
        self._last_state = None
        self._last_publish_at = 0.0
        self._topics = [{"topic": f"/{namespace}/state/estop", "format": "data/json"}]
        self._default_url = os.getenv("HELIOS_STATE_URL") or config.get("state_url")
        self._state_url = self._default_url
        self._clients = clients or self._new_clients(self._state_url)

    def _new_clients(self, url):
        # SharedStreamFeedback expires each view, but any healthy topic keeps
        # its socket alive. A silent estop subscription must reconnect on its own.
        return (
            self._new_subscription(url, SOURCE_TOPIC, parse_estop, "estop"),
            self._new_subscription(url, POWER_TOPIC, parse_power, "power"),
            StreamFeedbackClient(
                url, parser=parse_uptime, data_key="uptime",
                periodic_request={"jsonrpc": "2.0", "id": UPTIME_REQUEST_ID,
                                  "method": "system/uptime", "params": {}},
                request_interval_s=UPTIME_POLL_S, stale_timeout_s=3 * UPTIME_POLL_S,
                **self._connection,
            ),
        )

    def _new_subscription(self, url, topic, parser, key):
        return StreamFeedbackClient(
            url, parser=parser, data_key=key,
            subscription={"jsonrpc": "2.0", "method": "subscribe", "params": [topic]},
            stale_timeout_s=self._stale_timeout, **self._connection,
        )

    def configure_state_url(self, url, staged):
        """Join the joints switch and return old clients for cleanup outside both locks."""
        with self._lock:
            if url == self._state_url:
                return ()
            replacement = self._new_clients(url)
            if self._running:
                for client in replacement:
                    staged.callback(client.stop)
                    client.start()
            previous, self._clients = self._clients, replacement
            self._state_url = url
            self._last_state = None  # Publish the new source on the next timer tick.
            # A concurrent stop owns its detached clients, including retries.
            return () if previous is self._pending_stop else previous

    def get_tools(self):
        return [tool(
            "estop", "sensor",
            "只读报告 iNex 硬件急停、软件急停和上身关节上电状态。"
            "source 为 deployment 时读取部署地址，override 表示读取其他地址，不能据此判断运动控制器的急停状态。"
            "work_time 为 iNex 控制服务连续运行时间（秒）。无有效数据时对应字段为 null。",
            topic_out=self._topics,
        )]

    def start(self):
        with self._lifecycle:
            self._finish_stop()
            self._start()

    def _start(self):
        with ExitStack() as rollback, self._lock:
            if self._running:
                return
            if self._ros2 is not None:
                from rclpy.node import Node
                from std_msgs.msg import String

                node = Node("helios_estop", context=self._ros2.ctx_core)
                try:
                    publisher = node.create_publisher(String, self._topics[0]["topic"], 1)
                    node.create_timer(0.1, self._publish)
                    self._ros2.executor_core.add_node(node)
                except Exception:
                    node.destroy_node()
                    raise
                self._node = node
                self._publisher = publisher
                self._message_type = String
            try:
                for client in self._clients:
                    client.start()
                self._running = True
            except Exception:
                self._detach(rollback)
                raise

    def stop(self):
        with self._lifecycle, ExitStack() as cleanup, self._lock:
            self._detach(cleanup)

    def _detach(self, cleanup):
        # Stop exposing live data before releasing the timer lock. ExitStack
        # tears down ROS and joins workers only after that lock is released.
        self._running = False
        if not self._pending_stop:
            self._pending_stop = self._clients
        cleanup.callback(self._finish_stop)
        if self._node is not None:
            cleanup.callback(self._node.destroy_node)
            cleanup.callback(self._ros2.executor_core.remove_node, self._node)
        try:
            self._publish(force=True)
        finally:
            self._node = self._publisher = self._last_state = None

    def _finish_stop(self):
        # Keep the clients on failure: start() must not reuse a dying worker.
        if not self._pending_stop:
            return
        with ExitStack() as workers:
            for client in reversed(self._pending_stop):
                workers.callback(client.stop)
        with self._lock:
            self._pending_stop = ()

    def payload(self):
        with self._lock:
            # Motion stays on the deployment endpoint when joints switches.
            source = "deployment" if self._state_url == self._default_url else "override"
            if not self._running:
                return {"source": source, "is_estop": None, "is_remote_estop": None, "is_power_on": None,
                        "work_time": None, "state": "idle"}
            snapshot, power, uptime = (client.snapshot() for client in self._clients)
        data = snapshot["estop"] if snapshot["available"] else {}
        return {
            "source": source,
            "is_estop": data.get("is_estop"),
            "is_remote_estop": data.get("is_remote_estop"),
            "is_power_on": power["power"] if power["available"] else None,
            "work_time": uptime["uptime"] + uptime["age_ms"] // 1000 if uptime["available"] else None,
            "state": "estop_active" if data.get("estop_active") else snapshot["state"],
        }

    def _publish(self, *, force=False):
        with self._lock:
            if self._publisher is None:
                return
            payload = self.payload()
            state = (payload["is_estop"], payload["is_remote_estop"],
                     payload["is_power_on"], payload["state"], payload["work_time"] is not None)
            now = time.monotonic()
            # Send state changes on the next timer tick and refresh unchanged
            # state once a second so new viewers still receive a snapshot.
            if not force and state == self._last_state and now - self._last_publish_at < 1.0:
                return
            msg = self._message_type()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self._publisher.publish(msg)
            self._last_state = state
            self._last_publish_at = now

    def dispatch(self, action, args):
        if args.get("_tool_name", "estop") != "estop":
            return None
        if action == "info":
            return self.get_tools()[0]
        if action in ("estop", "read"):
            return {"data": self.payload(), "topic_out": self._topics}
        if action in ("start", "config"):
            if args.get("state_url") not in (None, ""):
                raise ValueError("Configure the shared state_url on the joints card")
            if action == "start":
                self.start()
            return {"state": "running" if action == "start" else "configured", "topic_out": self._topics}
        if action == "stop":
            self.stop()
            return {"state": "idle", "topic_out": self._topics}
        raise ValueError(f"unsupported estop action: {action}")
