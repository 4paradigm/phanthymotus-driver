"""Opt-in vendor charging commands. Requires an integrated shared chassis interlock."""
from charge_protocol import COMMANDS, items, read_native_charge
from common.vendor_runtime import action_schema, tool

ALLOWED = {"dock":(0,), "exit":(2,5), "cancel":(1,), "stop_exit":(3,), "reset":(4,)}

class M20ChargePlugin:
    def __init__(self,nodes):
        self.nodes=nodes
    def get_tool(self):
        schema=action_schema({
            "dock":(["confirm"],"Request approach/charging; robot must be staged in front of dock"),
            "exit":(["confirm"],"Request exit from dock"),
            "cancel":(["confirm"],"Cancel approach"),
            "stop_exit":(["confirm"],"Stop exiting dock"),
            "reset":(["confirm"],"Reset reported fault; separately authorized")
        },{"confirm":{"type":"boolean"}})
        schema["x-is-dangerous"]=True
        schema["x-resource"]=["base"]
        return tool("charging","actuator","Autonomous charging control; disabled until shared chassis interlock verified",schema)
    def start(self):pass
    def stop(self):pass  # Lifecycle stop is not a request to leave the dock.
    def _ready(self):
        cfg=self.nodes.config.get("charging",{})
        return cfg.get("enabled") is True and cfg.get("dock_verified") is True and callable(getattr(self.nodes,"charging_interlock",None))
    def dispatch(self,action,args):
        if action in ("start","info"):
            return {"state":"ready" if self._ready() else "disabled","control_enabled":self._ready(),
                    "physical_confirmed":False}
        if action=="stop":
            return {"state":"idle","physical_confirmed":False,"note":"lifecycle only; no exit command"}
        if action not in COMMANDS:return None
        cfg=self.nodes.config.get("charging",{})
        if not self._ready() or args.get("confirm") is not True:
            return {"state":"error","reason":"dock or shared control interlock not authorized"}
        if action=="reset" and cfg.get("allow_reset") is not True:
            return {"state":"error","reason":"reset disabled"}
        try:
            # The shared interlock must retain the chassis reservation across
            # asynchronous dock/exit and on ambiguous outcomes. A per-call lock
            # alone is insufficient; standalone branch intentionally has no guard.
            with self.nodes.charging_interlock(action):
                before=read_native_charge(self.nodes.native)
                if before["state_raw"] not in ALLOWED[action] or before["data_status"]!="fresh":
                    return {"state":"error","reason":"ineligible reported charge state","before":before}
                reply=self.nodes.native.request(2,24,{"Charge":COMMANDS[action]})
                items(reply,2,24)
                return {"state":"reply_received","command":action,"before":before,
                        "physical_confirmed":False,"completion_confirmed":False}
        except (OSError,ValueError,TypeError,KeyError,RuntimeError):
            return {"state":"error","reason":"interlock or native response unavailable; outcome unconfirmed",
                    "physical_confirmed":False,"completion_confirmed":False}
