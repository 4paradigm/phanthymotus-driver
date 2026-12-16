"""Read-only waist state sensor separated from the actuator resource."""

from common.vendor_runtime import action_schema, tool


class WaistStateSensor:
    PREFIX = "waist_state"

    def __init__(self, config, card):
        self.config = config
        self.card = card
        self.control = card.control

    def get_tool(self):
        schema = action_schema(
            {
                "info": ([], "Show read-only waist state sensor capabilities"),
                "status": ([], "Read waist angles, velocity, power, mode, e-stop, limits and lease owner"),
                "start": ([], "Start the read-only state sensor without sending motion"),
                "stop": ([], "Stop the read-only state sensor"),
            },
            {},
        )
        schema["x-action-params"] = {
            "info": {"params": [], "description": "Show sensor capabilities"},
            "status": {"params": [], "description": "Read-only waist status"},
            "start": {"params": [], "description": "Start the state sensor"},
            "stop": {"params": [], "description": "Stop the state sensor"},
        }
        return tool(
            self.PREFIX,
            "sensor",
            "Read-only Helios waist state: angles, velocity, power, mode, e-stop, "
            "soft limits, control owner and cleanup status, outside the actuator barrier.",
            schema,
        )

    def start(self):
        return {"state": "running"}

    def stop(self):
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action in ("info", "waist_state"):
            return self.get_tool()
        if action == "status":
            return self.card._status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        return None
