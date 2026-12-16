"""Q1 visual navigation card producing a standard motus.control/1 velocity stream."""

from .vendor.plugins.navi import NaviPlugin

CARD_NAME = "navi"
PLAN_TOPIC = "/primebot_q1/navi/plan"
VIEW_TOPIC = "/primebot_q1/navi/view"


class Q1Navi(NaviPlugin):
    COMMAND_SOURCE = "mcp__primebot_q1_navi__navi"

    def __init__(self, executor):
        super().__init__({"topic": PLAN_TOPIC, "view_topic": VIEW_TOPIC}, executor)

    @staticmethod
    def _navigation_outputs():
        return [
            {"topic": PLAN_TOPIC, "format": "control/velocity",
             "desc": "motus.control/1 Q1 机身速度"},
            {"topic": VIEW_TOPIC, "format": "image/jpeg", "desc": "导航深度与决策叠加图"},
        ]

    def get_tools(self):
        definition, = super().get_tools()
        definition["name"] = CARD_NAME
        definition["description"] = (
            "PrimeBot Q1 visual navigation planner. Uses object detections, depth maps, and "
            "odometry to produce a standard body velocity stream. Connect the control/velocity "
            "output to a separate loco_servo card. This card does not control the base directly."
        )
        actions = definition["inputSchema"]["x-action-params"]
        actions["start"]["description"] = "启动导航规划并接收画布传入的传感器和下游控制接口信息。"
        actions["stop"]["description"] = "停止导航规划并释放输入订阅。"
        definition["topic_out"] = self._navigation_outputs()
        return [definition]

    def dispatch(self, action, args):
        return super().dispatch("info" if action == CARD_NAME else action, args)

    def _role_of(self, topic):
        if topic.endswith("/camera_rgb"):
            return "image"
        return super()._role_of(topic)

    def _info(self):
        return {**super()._info(), "downstream_dry_run": self._descriptor.get("dry_run") is not False,
                "topic_out": self._navigation_outputs()}

    def _stop_navigation(self):
        with self._lock:
            result = super()._stop_navigation()
            self._publish_stop_frame(self._publisher)
            return result

    def _halt(self, halted):
        with self._lock:
            result = super()._halt(halted)
            if halted:
                self._publish_stop_frame(self._publisher)
            return result

    def _publish_final_frame(self, publisher):
        self._publish_stop_frame(publisher)

    def _publish_stop_frame(self, publisher):
        if publisher is None:
            return
        try:
            from std_msgs.msg import String
            import json
            import time
            now = time.time()
            message = self._command_message([0.] * 6, now, int(now * 1000))
            output = String()
            output.data = json.dumps(message, ensure_ascii=False)
            publisher.publish(output)
        except Exception as exc:  # noqa: BLE001
            import logging
            logging.getLogger(__name__).warning("could not publish navi stop frame: %s", exc)
