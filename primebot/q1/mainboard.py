"""Read the Q1 RK3576 temperature sensors exposed by the on-board Linux kernel."""
import json
import time
from pathlib import Path
from threading import Lock

from common.vendor_runtime import action_schema, tool


THERMAL_ROOT = Path("/sys/class/thermal")
PLATFORM_DEVICES = Path("/sys/bus/platform/devices")
ZONE_FIELDS = {
    "soc-thermal": "soc_c",
    "bigcore-thermal": "bigcore_c",
    "little-core-thermal": "little_core_c",
    "ddr-thermal": "ddr_c",
    "npu-thermal": "npu_c",
    "gpu-thermal": "gpu_c",
}


def has_rk3576_sensor(devices):
    for alias in devices.glob("*tsadc*/modalias"):
        try:
            if "rockchip,rk3576-tsadc" in alias.read_text(encoding="ascii"):
                return True
        except (OSError, UnicodeError):
            continue
    return False


def read_temperatures(thermal_root):
    values = dict.fromkeys(ZONE_FIELDS.values())
    for zone in thermal_root.glob("thermal_zone*"):
        try:
            field = ZONE_FIELDS.get((zone / "type").read_text(encoding="ascii").strip())
            if field:
                values[field] = int((zone / "temp").read_text(encoding="ascii")) / 1000
        except (OSError, ValueError):
            continue
    return values


class MainboardCard:
    PREFIX = "mainboard"

    def __init__(self, namespace, ros):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.message_type = String
        self.output = [{"topic": f"/{namespace}/{self.PREFIX}", "format": "data/json"}]
        self.node = Node("primebot_q1_mainboard", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.output[0]["topic"], 1)
        ros.executor_core.add_node(self.node)
        self.on_board = has_rk3576_sensor(PLATFORM_DEVICES)
        self.lock = Lock()
        self.timer = None
        self.active = True
        self.closed = False
        self.latest = {"state": "waiting"}

    def get_tool(self):
        return tool(self.PREFIX, "sensor", "Q1 motion-control board temperatures in °C for the RK3576 SoC, "
                    "big and little CPU cores, DDR, NPU, and GPU",
                    action_schema({"info": ([], "Show the latest sample"), "start": ([], "Resume publishing"),
                                   "stop": ([], "Pause publishing")}, {}), topic_out=self.output)

    def start(self):
        self.timer = self.node.create_timer(2.0, self.tick)

    def tick(self):
        with self.lock:
            if self.closed or not self.active:
                return
            values = read_temperatures(THERMAL_ROOT) if self.on_board else dict.fromkeys(ZONE_FIELDS.values())
            available = sum(value is not None for value in values.values())
            state = "unavailable"
            if available:
                state = "live" if available == len(values) else "partial"
            self.latest = {"state": state, "stamp_ms": time.time_ns() // 1_000_000, **values}
            payload = json.dumps({"mainboard": self.latest}, allow_nan=False)
            self.publisher.publish(self.message_type(data=payload))

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                self.active = True
            elif action == "stop":
                self.active = False
            elif action not in ("info", self.PREFIX):
                return None
            return {"state": "running" if self.active else "idle", "topic_out": self.output,
                    "data": {"mainboard": self.latest}}

    def stop(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            if self.timer is not None:
                self.timer.cancel()
            self.node.destroy_node()
