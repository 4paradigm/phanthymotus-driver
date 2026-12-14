"""Single passive charge-state stream and optional on-demand native status."""
from charge_protocol import read_native_charge
from telemetry_sample import RecentSample

def project_ros(raw, stamp):
    raw = raw if isinstance(raw, dict) else {}
    state = raw.get("state")
    error = raw.get("error_code")
    valid = type(state) is int and -2**31 <= state < 2**31 and type(error) is int and 0 <= error < 2**32
    return {"state_raw": state if valid else None, "error_code_raw": error if valid else None,
            "valid": valid, "source": "/CHARGE_STATUS", "received_at_ms": stamp,
            "charge_state": None, "dock_detected": None, "reported_charging": None,
            "reported_docked": None, "semantics_verified": False}

class ChargeStatus(RecentSample):
    def __init__(self):
        super().__init__(project_ros, lambda s: s["valid"], 3.)

def dispatch_status(nodes, action):
    stream = nodes.streams["charge_status"]
    if action == "stop":
        return {"state":"idle","shared_sampling":True}
    if action not in ("start","info","query","charge_status"):
        return None
    ros = nodes.charge_status.snapshot()
    result = {"state":"ready" if ros["data_status"]=="fresh" else "waiting",
              "ros":ros,"native":None,"dock_detected":None,"shared_sampling":True,
              "topic_out":[{"topic":stream["topic"],"format":stream["format"]}]}
    if action in ("query","charge_status"):
        if nodes.config.get("charge_status_native_query") is not True:
            result["native_status"]="disabled"
        else:
            try:
                sample=read_native_charge(nodes.native)
                result["native"]=sample
                result["native_status"]=sample["data_status"]
                if sample["data_status"]=="fresh":result["state"]="ready"
            except (OSError, ValueError, TypeError, KeyError, RuntimeError):
                result["native_status"]="unavailable"
    return result
