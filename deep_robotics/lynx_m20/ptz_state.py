"""Read-only PTZ position. Raw position scales and motion flags require evidence."""
import math
import time
import threading
from hikvision_client import Client, positive_id, parse_xml, local_name
from common.vendor_runtime import tool, action_schema


def parse_status(raw):
    root = parse_xml(raw, "PTZStatus")
    values = {}
    for n in root.iter():
        name = local_name(n.tag)
        if name in ("azimuth", "elevation", "absoluteZoom"):
            if name in values:
                raise ValueError("duplicate PTZ status field")
            values[name] = float(n.text)
    if set(values) != {"azimuth", "elevation", "absoluteZoom"} or not all(math.isfinite(v) for v in values.values()):
        raise ValueError("incomplete or non-finite PTZ status")
    return {"raw_status": values, "pan_deg": None, "tilt_deg": None,
            "zoom_ratio": None, "moving": None, "preset_id": None,
            "units_verified": False, "source": "ISAPI PTZStatus"}


class PTZState:
    PREFIX = "ptz_state"

    def __init__(self, cfg, client=None):
        self.cfg, self.client = cfg, client or Client(cfg)
        self.lock = threading.Lock()

    def get_tool(self):
        return tool(self.PREFIX, "sensor", "Read-only PTZ feedback; raw angles/zoom until verified",
                    action_schema({"query":([], "Read current position")}, {}))

    def start(self): pass
    def stop(self): return {"state":"idle"}

    def dispatch(self, action, args):
        if action == "stop":
            return self.stop()
        if action not in ("start","info","query",self.PREFIX):
            return None
        if self.cfg.get("enabled") is not True:
            return {"state":"error","data_status":"unavailable","error":"disabled"}
        if action == "start":
            return {"state":"running"}
        with self.lock:
            try:
                ch = positive_id(self.cfg.get("channel_id"))
                sample = parse_status(self.client.request(f"/ISAPI/PTZCtrl/channels/{ch}/status"))
                return {"state":"ready","data_status":"fresh","received_at_ms":int(time.time()*1000),**sample}
            except (OSError, ValueError, TypeError, KeyError, RuntimeError):
                return {"state":"error","data_status":"unavailable","raw_status":None,
                        "pan_deg":None,"tilt_deg":None,"zoom_ratio":None,"moving":None,
                        "preset_id":None,"error":"source unavailable or invalid"}


def build(nodes, namespace, cfg):
    return PTZState(cfg)
