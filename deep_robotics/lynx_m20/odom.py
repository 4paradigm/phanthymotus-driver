"""Velocity-only odometry derived from the shared M20 motion subscription."""

from common.odom import build_interface, build_sample, mean_twist, resolve_stamp_ms
from common.vendor_runtime import tool


def _motion_stamp_ms(stamp):
    sec, ns = stamp.get("sec"), stamp.get("nanosec", 0)
    if type(sec) is int and sec > 0 and type(ns) is int and 0 <= ns < 1_000_000_000:
        return sec * 1000 + ns // 1_000_000
    return None


class M20OdomPlugin:
    PREFIX = "odom"
    RATE_HZ = 10

    def __init__(self, nodes, namespace):
        from std_msgs.msg import String

        self.nodes = nodes
        self._string_type = String
        topic = f"/{namespace}/lynx_m20/state/odom"
        self.topic_out = [{"topic": topic, "format": "state/odom"}]
        nodes.streams[self.PREFIX] = dict(self.topic_out[0], robot_topic=nodes.streams["motion_info"]["robot_topic"])
        self.publisher = nodes.core.create_publisher(String, topic, 10)
        # The timer and motion subscription share the node's mutually exclusive callback group.
        self._twists = []
        nodes.robot.create_timer(1 / self.RATE_HZ, self._publish_window)

    def get_tool(self):
        return tool(self.PREFIX, "sensor", f"山猫 M20 机体速度（{self.RATE_HZ} Hz 窗口均值，不含位姿）",
                    topic_out=self.topic_out)

    def start(self):
        """The shared node starts the timer with its subscriptions."""

    def stop(self):
        """The shared node releases the timer and bridge on bundle shutdown."""

    def observe(self, motion, received_at, received_ms, stamp):
        # M20Nodes already normalizes non-finite inputs to None. Exclude JSON booleans too.
        vx, vy, wz = (motion.get(key) for key in ("vel_x", "vel_y", "vel_yaw"))
        if not any(type(v) in (int, float) for v in (vx, vy, wz)):
            return
        self._twists.append((vx, vy, None, None, None, wz))
        self._latest = motion, received_at, received_ms, stamp

    def _publish_window(self):
        if not self._twists:
            return
        twists, self._twists = self._twists, []
        motion, received_at, received_ms, stamp = self._latest
        stamp_ms, provenance = resolve_stamp_ms(
            vendor_ms=_motion_stamp_ms(stamp), received_ms=received_ms, allow_future=False,
        )
        vendor = dict(provenance, samples=len(twists), motion_state=motion.get("motion_state"),
                      gait_state=motion.get("gait_state"))
        if self.nodes.is_pro:
            vendor["localization"] = self.nodes.native.localization()
        sample = build_sample(stamp_ms=stamp_ms, twist=mean_twist(twists), vendor=vendor)
        self.nodes.publish_json(self.PREFIX, self.publisher, self._string_type, sample, received_at)

    def dispatch(self, action, args):
        if action == "stop":
            return {"state": "idle"}
        sample, status = self.nodes.stream_snapshot(self.PREFIX)
        # Report the last published sample's clock, with receipt time as the initial fallback.
        source = sample["vendor"]["stamp_source"] if sample else "received"
        interface = build_interface(provides=["vx", "vy", "wz"], rate_hz=self.RATE_HZ,
                                    timing={"stamp_source": source})
        stream_state = "running" if status["state"] == "fresh" else status["state"]
        state = {"info": "ready", "start": "running"}.get(action, stream_state)
        result = dict(self.nodes.streams[self.PREFIX], state=state, stream_state=stream_state,
                      stream_status={self.PREFIX: status}, topic_out=self.topic_out, odom_interface=interface)
        if "error" in status:
            result.update(state="error", error=status["error"])
        return result
