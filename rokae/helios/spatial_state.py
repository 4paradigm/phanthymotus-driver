"""Localization validity and mapping mode reported by the chassis monitor."""

import json
import math

from google.protobuf.message import DecodeError

from .chassis_battery_pb2 import UiDatagram


class ChassisMapState:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_key = None

    def __call__(self, raw):
        try:
            frame = UiDatagram.FromString(raw)
        except DecodeError as exc:
            raise ValueError("invalid chassis Protobuf frame") from exc
        if not frame.HasField("robot_base"):
            return None
        base = frame.robot_base
        loc = base.locate
        if not loc.update_time:
            return None
        pool = json.loads(base.data_pool or "{}")
        if not isinstance(pool, dict):
            raise ValueError("invalid chassis data pool")
        # The VMR industrial monitor uses Number(dataPool.mapping) === 1.
        # A populated pool omits this flag outside mapping. An empty pool gives no state.
        mapping = {"0": False, "1": True}.get(str(pool.get("mapping", 0))) if pool else None
        pose = loc.current_state
        located = (loc.locate == 1 and loc.HasField("current_state")
                   and all(math.isfinite(v) for v in (pose.x, pose.y, pose.theta)))
        key = (loc.update_time, located, mapping)
        if key == self.last_key:
            return None
        self.last_key = key
        return {"mapping": mapping, "located": located}
