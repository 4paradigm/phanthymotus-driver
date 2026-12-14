"""Native M20 charge contract, from vendor Android SDK BasicStatus and CommandId."""
import time

STATES = {0: "idle", 1: "approaching_dock", 2: "charging", 3: "exiting_dock",
          4: "fault", 5: "docked_not_charging"}
COMMANDS = {"dock": 1, "exit": 0, "reset": 2, "cancel": 3, "stop_exit": 4}

def items(reply, typ, cmd):
    if not isinstance(reply, dict):
        raise ValueError("missing reply")
    body = reply.get("PatrolDevice")
    if not isinstance(body, dict) or (body.get("Type"), body.get("Command")) != (typ, cmd):
        raise ValueError("unmatched reply")
    data = body.get("Items")
    if not isinstance(data, dict):
        raise ValueError("missing Items")
    for source in (body, data):
        for key in ("ErrorCode", "ErrCode"):
            if key in source and (type(source[key]) not in (int, str) or source[key] not in (0, "0")):
                raise ValueError("device returned error")
        if source.get("Error") not in (None, False, 0, "0", ""):
            raise ValueError("device returned error")
        for key in ("Code", "Result", "Ret"):
            if key in source and source[key] not in (0, "0", None):
                raise ValueError("unverified result")
    return data

def read_native_charge(native):
    data = items(native.request(1002, 6), 1002, 6)
    basic = data.get("BasicStatus")
    if not isinstance(basic, dict):
        raise ValueError("missing BasicStatus")
    code = basic.get("Charge")
    if type(code) is not int:
        raise ValueError("missing integer Charge")
    state = STATES.get(code)
    return {"source": "BasicStatus.Charge", "state_raw": code,
            "charge_state": state, "data_status": "fresh" if state is not None else "invalid",
            "reported_charging": code == 2 if state is not None else None,
            "reported_docked": code in (2, 5) if state is not None else None,
            "dock_detected": None, "physical_confirmed": False,
            "received_at_ms": int(time.time()*1000)}
