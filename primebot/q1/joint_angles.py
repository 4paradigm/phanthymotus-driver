"""Read-only name and position projection of the Q1 joint telemetry."""
import json

from common.vendor_runtime import action_schema, tool


class JointAnglesCard:
    PREFIX = "joint_angles"

    def __init__(self, namespace, node, message_type):
        self.message_type = message_type
        self.topic = f"/{namespace}/state/joint_angles"
        self.output = [{"topic": self.topic, "format": "data/json"}]
        self.publisher = node.create_publisher(message_type, self.topic, 5)
        self.enabled = True

    def get_tool(self):
        return tool(self.PREFIX, "sensor",
                    "启元 Q1 实时关节角度，只读，仅 name + q（rad），是 joints 卡片的精简版。",
                    action_schema({"info": ([], "关节角度与数据话题")}, {}),
                    topic_out=self.output)

    @staticmethod
    def project(payload):
        result = {key: payload[key] for key in (
            "state", "stale", "age_s", "source_age_s", "timestamp_ms",
            "source", "position_unit", "expected_count", "error",
        )}
        result["joints"] = [{"name": joint["name"], "q": joint["q"]} for joint in payload["joints"]]
        return result

    def publish(self, payload):
        self.publisher.publish(self.message_type(data=json.dumps(self.project(payload), allow_nan=False)))

    def dispatch(self, action, payload):
        if action not in ("start", "stop", "info", "status", self.PREFIX):
            return None
        if action in ("start", "stop"):
            self.enabled = action == "start"
        return {"state": "running" if self.enabled else "idle", "topic_out": self.output,
                "data": self.project(payload())}
