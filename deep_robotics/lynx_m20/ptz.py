"""Read PTZ channel status and advertised capabilities.
Motion is deliberately deferred until device-supported stop and limits are verified.
"""
from hikvision_client import Client,positive_id,parse_xml,local_name
from optional_query import QueryCard
def parse_status(raw):
    root=parse_xml(raw,"PTZStatus")
    values={}
    for n in root.iter():
        name=local_name(n.tag)
        if name in ("azimuth","elevation","absoluteZoom"):
            values[name]=float(n.text)
    import math
    if not values or not all(math.isfinite(v) for v in values.values()):raise ValueError("no finite PTZ fields")
    return {"raw_status":values,"units":"device-native; verify scale","control_supported":False}
def path(cfg):
    return f"/ISAPI/PTZCtrl/channels/{positive_id(cfg.get('channel_id'))}/status"
def build(nodes,namespace,cfg):
    client=Client(cfg)
    return QueryCard("ptz","Read-only PTZ position status; motion unavailable pending actual device verification",cfg,lambda:parse_status(client.request(path(cfg))))
