"""Native S10 control mode and gait commands and device feedback."""

import time

from basic_server import _protocol_int

# Mode is reported by BasicStatus on firmware exposing ControlUsageMode.
# MOTION_INFO only reports posture and gait.
GAITS = {"basic_flat": 0x1001, "basic_stairs": 0x1003, "navigation_flat": 0x3002, "navigation_stairs": 0x3003}
MODES = {"normal": 0, "navigation": 1, "assist": 2}
NAVIGATION = {"ControlUsageMode": MODES["navigation"], "Gait": GAITS["navigation_flat"]}


class S10ChassisSettings:
    def __init__(self, native, nodes=None):
        self.native, self.nodes = native, nodes

    def send(self, field, value, *, valid_until=None):
        options = {} if valid_until is None else {'valid_until': valid_until}
        if field == "Gait":
            return self.native.send(0x00100001, 0x00300002, {"GaitParam": value}, **options)
        return self.native.send(0x00100002, 0x00500002, {"Mode": value}, **options)

    def reported(self, field):
        if self.nodes is not None and field == "Gait":
            with self.nodes._motion_lock:
                gait, stamp = self.nodes.gait_state, self.nodes.motion_received_at
                if gait is not None and stamp is not None and 0 <= time.monotonic() - stamp <= 1:
                    return gait, stamp
        snapshot = self.native.snapshot()
        key = "1048676:15728640"
        report = snapshot.get("reports", {}).get(key, {})
        body = report.get("PatrolDevice", {}) if isinstance(report, dict) else {}
        items = body.get("Items", {}) if isinstance(body, dict) else {}
        basic = items.get("BasicStatus", {}) if isinstance(items, dict) else {}
        if not isinstance(basic, dict) or field not in basic:
            return None, None
        value = basic[field]
        try:
            value = _protocol_int(value) if type(value) in (int, str) else None
        except ValueError:
            value = None
        return value, snapshot.get("report_received_at", {}).get(key)
