"""Read-only PTZ position. Raw position scales and motion flags require evidence."""
import math
import time
from hikvision_client import Client, positive_id, parse_xml, local_name
from optional_query import QueryCard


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


class PTZState(QueryCard):
    PREFIX = "ptz_state"

    def __init__(self, cfg, client=None, *, nodes=None, namespace="lynx_m20", publish=None):
        self.client = client or Client(cfg)
        super().__init__(self.PREFIX, "Read-only PTZ status; device-native values until units verified",
                         cfg, self._read_status, namespace=namespace, nodes=nodes, publish=publish,
                         stream_format=stream_sample)

    def info(self):
        # Canvas asks for info when placing a card. An idle status must not poll
        # the device; only the explicit query action performs an idle read.
        if not self._running():
            if getattr(self,"_needs_drain",False):
                return super().info()
            return {"state":"idle","available":False,"running":False,
                    "stream_state":"idle","latest":None,
                    "topic_out":self.get_tool()["topic_out"]}
        return super().info()

    def _read_status(self):
        try:
            ch = positive_id(self.cfg.get("channel_id"))
            sample = parse_status(self.client.request(f"/ISAPI/PTZCtrl/channels/{ch}/status"))
            return {"state":"ready","data_status":"fresh","available":True,
                    "received_at_ms":int(time.time()*1000),**sample}
        except (OSError, ValueError, TypeError, KeyError, RuntimeError):
            return {"state":"error","data_status":"unavailable","available":False,
                    "received_at_ms":int(time.time()*1000),"raw_status":None,
                    "pan_deg":None,"tilt_deg":None,"zoom_ratio":None,"moving":None,
                    "preset_id":None,"units_verified":False,"source":"ISAPI PTZStatus",
                    "error":"source unavailable or invalid"}


def stream_sample(sample):
    # Canvas' existing JSON viewer displays scalars. Keep the query's raw object
    # and expose its values without pretending they are degrees or magnification.
    raw = sample.get("raw_status") or {}
    return {**sample,"raw_azimuth":raw.get("azimuth"),"raw_elevation":raw.get("elevation"),
            "raw_absolute_zoom":raw.get("absoluteZoom")}


def build(nodes, namespace, cfg):
    return PTZState(cfg, nodes=nodes, namespace=namespace)
