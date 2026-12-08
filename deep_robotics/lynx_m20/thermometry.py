"""Read configured thermometry rules using documented ISAPI response."""
import json,math
from hikvision_client import Client,positive_id
from optional_query import QueryCard
def parse(raw):
    obj=json.loads(raw)
    rows=obj["ThermometryRulesTemperatureInfoList"]["ThermometryRulesTemperatureInfo"]
    if not isinstance(rows,list) or not rows or len(rows)>256:raise ValueError("unexpected rules")
    out=[]
    for r in rows:
        values=[r[key] for key in ("minTemperature","averageTemperature","maxTemperature")]
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values) or not values[0]<=values[1]<=values[2]:
            raise ValueError("invalid temperature fields")
        frozen=r.get("isFreezedata")
        if frozen is not None and type(frozen) is not bool:raise ValueError("invalid frozen flag")
        out.append({"rule_id":r.get("id"),"min_c":values[0],"mean_c":values[1],"max_c":values[2],"frozen":frozen})
    return {"rules":out,"unit":"C","source":"configured ISAPI thermometry rules"}
def path(cfg):
    return f"/ISAPI/Thermal/channels/{positive_id(cfg.get('channel_id'))}/thermometry/{positive_id(cfg.get('scene_id'))}/rulesTemperatureInfo?format=json"
def build(nodes,namespace,cfg):
    client=Client(cfg)
    return QueryCard("thermometry","Read actual temperatures for configured device rules",cfg,lambda:parse(client.request(path(cfg))))
