"""MCP tools for the M20 heading-hold controller."""

from common.vendor_runtime import tool


class HeadingHoldPlugin:
    def __init__(self, nodes):
        self.nodes = nodes

    def get_tools(self):
        return [
            tool("heading_hold_enable", "actuator", "Enable the M20 yaw-only controller", {
                "type": "object",
                "required": ["target_yaw_deg", "max_corr_rate"],
                "properties": {
                    "target_yaw_deg": {"type": "number"},
                    "tolerance_deg": {"type": "number", "default": 2, "exclusiveMinimum": 0, "exclusiveMaximum": 35},
                    "max_corr_rate": {"type": "number", "exclusiveMinimum": 0, "maximum": 0.35,
                                      "description": "Correction speed limit in rad/s"},
                    "timeout_s": {"type": "number", "default": 30, "exclusiveMinimum": 0, "maximum": 60},
                },
            }),
            tool("heading_hold_state", "sensor", "Read the M20 heading-hold state", topic_out=self.topic_out()),
            tool("heading_hold_disable", "actuator", "Stop the M20 yaw controller and release the driver velocity stream"),
        ]

    def topic_out(self):
        return [{"topic": self.nodes.heading_hold_topic, "format": "data/json"}]

    def start(self):
        pass

    def stop(self):
        self.nodes.disable_heading_hold("driver_shutdown")

    def dispatch(self, action, args):
        name = args["_tool_name"]
        if action == "info":
            return {"state": "ready", **({"topic_out": self.topic_out()} if name == "heading_hold_state" else {})}
        if action == "start":
            # Canvas lifecycle starts the card, not the controller.
            return {"state": "running" if name == "heading_hold_state" else "ready"}
        if action == "stop":
            if name == "heading_hold_enable":
                self.nodes.disable_heading_hold("canvas_stop")
            return {"state": "idle"}
        if name == "heading_hold_state" and action in (name, "query"):
            return self.nodes.heading_hold_state()
        if action != name:
            raise ValueError(f"unsupported heading_hold action: {action}")
        if name == "heading_hold_disable":
            return self.nodes.disable_heading_hold()
        user_args = {key: value for key, value in args.items() if key != "_tool_name"}
        if not {"target_yaw_deg", "max_corr_rate"} <= user_args.keys():
            raise ValueError("target_yaw_deg and max_corr_rate are required")
        return self.nodes.enable_heading_hold(**user_args)
