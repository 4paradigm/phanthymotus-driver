"""Operator status panel for the existing preset_postures card."""
from pathlib import Path


PROTOCOL = "motus.workbench/1"


def add_status_panel(schema):
    properties = schema["properties"]
    action = properties["action"]
    action["enum"].extend(["action_status", "report_observation"])
    # Core uses these titles in its selector. Keep a valid oneOf for every enum value.
    action["oneOf"] = [
        {"const": name, "title": "动作状态" if name == "action_status" else name}
        for name in action["enum"]
    ]
    properties["request_id"] = {"type": "string", "x-ui-hidden": True}
    properties["observed"] = {
        "type": "string", "enum": ["completed", "stopped"], "x-ui-hidden": True,
    }
    # Operations absent from x-action-params are not advertised as agent actions.
    # Core's workbench protocol requires info and stop in its capability declaration.
    schema["x-workbench"] = {
        "protocol": PROTOCOL, "title": "动作状态", "entry": "action_status",
        "actions": ["info", "stop", "report_observation"],
    }


def status_panel():
    page = Path(__file__).with_name("preset_status.html")
    return {"protocol": PROTOCOL, "html": page.read_text(encoding="utf-8")}
