"""Velocity-only odometry derived from the shared M20 motion subscription."""

from common.odom import MAX_CLOCK_SKEW_MS, build_interface, build_sample, mean_twist, resolve_stamp_ms
from common.vendor_runtime import tool


class M20OdomPlugin:
    PREFIX = "odom"
    RATE_HZ = 10

    def __init__(self, nodes, namespace):
        from std_msgs.msg import String

        self.nodes, self._string_type = nodes, String
        topic = f"/{namespace}/lynx_m20/state/odom"
        self.topic_out = [{"topic": topic, "format": "state/odom"}]
        nodes.streams[self.PREFIX] = dict(self.topic_out[0], **nodes.internal_streams["motion_info"])
        self.publisher = nodes.core.create_publisher(String, topic, 10)
        self.interface = build_interface(provides=["vx", "vy", "wz"], rate_hz=self.RATE_HZ,
                                         timing={"stamp_source": "received"})
        self._window = []
        nodes.robot.create_timer(1 / self.RATE_HZ, self._publish_window)

    def get_tool(self):
        return tool(self.PREFIX, "sensor", f"山猫 M20 机体速度（{self.RATE_HZ} Hz 均值，不含位姿）", topic_out=self.topic_out)

    def start(self): pass
    def stop(self): pass

    def observe(self, motion, received_at, received_ms, stamp):
        vx, vy, wz = (motion.get(key) for key in ("vel_x", "vel_y", "vel_yaw"))
        if any(type(v) in (int, float) for v in (vx, vy, wz)):
            with self.nodes.lock:
                self._window.append(((vx, vy, None, None, None, wz), motion, received_at, received_ms, stamp))

    def _publish_window(self):
        with self.nodes.lock:
            window, self._window = self._window, []
        if not window:
            return
        _, motion, received_at, received_ms, stamp = window[-1]
        sec, ns = stamp.get("sec"), stamp.get("nanosec", 0)
        vendor_ms = None
        if type(sec) is int and type(ns) is int and sec >= 0 and 0 <= ns < 1_000_000_000 and (sec or ns):
            vendor_ms = sec * 1000 + ns // 1_000_000
        # A future timestamp fails is_fresh even when the clocks differ by only a few ms.
        skew = 0 if vendor_ms and vendor_ms > received_ms else MAX_CLOCK_SKEW_MS
        stamp_ms, vendor = resolve_stamp_ms(vendor_ms=vendor_ms, received_ms=received_ms, max_skew_ms=skew)
        vendor.update(samples=len(window), motion_state=motion.get("motion_state"), gait_state=motion.get("gait_state"))
        if self.nodes.is_pro:
            vendor["localization"] = self.nodes.native.localization()
        sample = build_sample(stamp_ms=stamp_ms, twist=mean_twist(row[0] for row in window), vendor=vendor)
        if self.nodes._publish_json(self.PREFIX, self.publisher, self._string_type, sample):
            self.nodes._record_stream(self.PREFIX, sample, received_at)

    def dispatch(self, action, args):
        if action == "stop":
            return {"state": "idle"}
        _, status = self.nodes.stream_snapshot(self.PREFIX)
        stream_state = "running" if status["state"] == "fresh" else status["state"]
        state = {"info": "ready", "start": "running"}.get(action, stream_state)
        result = dict(self.nodes.streams[self.PREFIX], state=state, stream_state=stream_state,
                      stream_status={self.PREFIX: status}, topic_out=self.topic_out, odom_interface=self.interface)
        if "error" in status:
            result.update(state="error", error=status["error"])
        return result
