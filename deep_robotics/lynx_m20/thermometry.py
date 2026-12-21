"""Read-only configured temperature rules and verified radiometric snapshots."""
import base64
import http.client
import json
import math
import struct
import time
from email import policy
from email.parser import BytesParser

from common.vendor_runtime import action_schema, tool
from hikvision_client import Client, positive_id
from optional_query import QueryCard

MAX_RESPONSE=16*1024*1024
MAX_PIXELS=1024*1024


def parse(raw):
    obj=json.loads(raw)
    rows=obj["ThermometryRulesTemperatureInfoList"]["ThermometryRulesTemperatureInfo"]
    if not isinstance(rows,list) or not rows or len(rows)>256:
        raise ValueError("unexpected rules")
    out=[]
    for r in rows:
        values=[r[key] for key in ("minTemperature","averageTemperature","maxTemperature")]
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values) or not values[0]<=values[1]<=values[2]:
            raise ValueError("invalid temperature fields")
        frozen=r.get("isFreezedata")
        if frozen is not None and type(frozen) is not bool:
            raise ValueError("invalid frozen flag")
        out.append({"rule_id":r.get("id"),"min_c":values[0] if frozen is False else None,
                    "mean_c":values[1] if frozen is False else None,
                    "max_c":values[2] if frozen is False else None,"frozen":frozen})
    return {"rules":out,"unit":"C","source":"configured ISAPI thermometry rules"}


def path(cfg):
    return f"/ISAPI/Thermal/channels/{positive_id(cfg.get('channel_id'))}/thermometry/{positive_id(cfg.get('scene_id'))}/rulesTemperatureInfo?format=json"


def decode_matrix(content_type,raw,channel):
    if not isinstance(content_type,str) or not content_type.lower().startswith("multipart/") or "\r" in content_type or "\n" in content_type or len(raw)>MAX_RESPONSE:
        raise ValueError("invalid multipart response")
    try:
        msg=BytesParser(policy=policy.default).parsebytes(
            b"Content-Type: "+content_type.encode("ascii")+b"\r\nMIME-Version: 1.0\r\n\r\n"+raw)
        parts=list(msg.iter_parts())
        if msg.defects or not 2<=len(parts)<=4 or any(p.defects or p.is_multipart() for p in parts):
            raise ValueError("invalid multipart layout")
        if parts[0].get_content_type()!="application/json":
            raise ValueError("missing matrix descriptor")
        m=json.loads(parts[0].get_payload(decode=True))["JpegPictureWithAppendData"]
        w,h=m["jpegPicWidth"],m["jpegPicHeight"]
        if type(w) is not int or type(h) is not int or min(w,h)<1 or w*h>MAX_PIXELS:
            raise ValueError("invalid matrix dimensions")
        channels=[m[key] for key in ("channelID","channel") if key in m]
        if not channels or any(type(value) is not int or value!=channel for value in channels) or m.get("isFreezedata") is not False or m.get("temperatureDataLength")!=4:
            raise ValueError("channel/frozen/encoding not supported")
        n=m["p2pDataLen"]
        if type(n) is not int or n!=w*h*4:
            raise ValueError("wrong temperature data length")
        jpeg=m.get("jpegPicLen",0)
        visible=m.get("visiblePicLen",0)
        if type(jpeg) is not int or type(visible) is not int or min(jpeg,visible)<0:
            raise ValueError("invalid image lengths")
        if len(parts)!=2+int(jpeg>0)+int(visible>0):
            raise ValueError("multipart count mismatch")
        def image_payload_valid(payload):
            end=payload.rfind(b"\xff\xd9")
            return payload.startswith(b"\xff\xd8") and end>=2 and len(payload)-end-2<=4
        i=1
        if jpeg:
            pic=parts[i].get_payload(decode=True)
            if parts[i].get_content_type() not in ("image/jpeg","image/pjpeg") or len(pic)!=jpeg or not image_payload_valid(pic):
                raise ValueError("invalid thermal JPEG")
            i+=1
        binary=parts[i].get_payload(decode=True)
        if parts[i].get_content_type()!="application/octet-stream" or len(binary)!=n:
            raise ValueError("invalid matrix part")
        if visible:
            pic=parts[i+1].get_payload(decode=True)
            if parts[i+1].get_content_type() not in ("image/jpeg","image/pjpeg") or len(pic)!=visible or not image_payload_valid(pic):
                raise ValueError("invalid visible JPEG")
        return {"width":w,"height":h,"binary":binary,"received_at_ms":int(time.time()*1000)}
    except (KeyError,TypeError,IndexError,UnicodeError,AttributeError) as exc:
        raise ValueError("invalid radiometric response") from exc


def measure(matrix,x,y,width,height):
    w,h=matrix["width"],matrix["height"]
    if any(type(v) is not int for v in (x,y,width,height)) or min(x,y)<0 or min(width,height)<1 or x+width>w or y+height>h:
        raise ValueError("region outside thermal pixel coordinates")
    values=[]
    for row in range(y,y+height):
        for (v,) in struct.iter_unpack("<f",matrix["binary"][4*(row*w+x):4*(row*w+x+width)]):
            if math.isfinite(v):
                values.append(v)
    return {"min_c":min(values) if values else None,"max_c":max(values) if values else None,
            "mean_c":math.fsum(values)/len(values) if values else None,
            "valid_pixels":len(values),"total_pixels":width*height}


class Thermometry(QueryCard):
    def __init__(self,nodes,namespace,cfg,client=None):
        self.nodes,self.client=nodes,client or Client(cfg)
        self.pub=None
        self.summary_pub=None
        super().__init__("thermometry","Verified Celsius radiometry",cfg,self._rules,
                         namespace=namespace,publish=self._publish_sample,stream_query=self._stream_matrix)
        self.topic=f"/{namespace}/lynx_m20/thermometry/matrix"
        self.summary_topic=f"/{namespace}/lynx_m20/thermometry"
        self._stream_lock=self._query_lock

    def get_tool(self):
        schema=action_schema({"info":([], "Read configuration without device I/O"),
                              "start":([], "Start radiometric matrix sampling"),"stop":([], "Stop sampling"),
                              "query":([], "Read existing rules"),"matrix":([], "Read and publish one radiometric matrix"),
                              "point":(["x","y"],"Read pixel temperature"),"region":(["x","y","width","height"],"Read region temperature statistics")},
                             {k:{"type":"integer","minimum":0 if k in ("x","y") else 1} for k in ("x","y","width","height")})
        return tool("thermometry","sensor","Read-only thermal measurements in verified Celsius units",schema,
                    topic_out=[{"topic":self.topic,"format":"data/json"},
                               {"topic":self.summary_topic,"format":"data/json"}])

    def info(self):
        with self.lock:
            running=self._running()
            if self._worker is not None and self._worker.is_alive() and self._halt.is_set():
                return super().info()
            sample=self._latest if running else None
            summary={k:v for k,v in (sample or {}).items() if k!="data"}
            return {**summary,"state":"running" if running else "idle","running":running,
                    "available":summary.get("available",False),
                    "data_status":summary.get("data_status","unavailable"),
                    "topic_out":self.get_tool()["topic_out"]}

    def prepare_core(self):
        # CoreBridge publisher lanes must be registered before its process starts.
        from std_msgs.msg import String
        if self.pub is None:
            self.pub = self.nodes.core.create_publisher(String, self.topic, 1)
        if self.summary_pub is None:
            self.summary_pub = self.nodes.core.create_publisher(String, self.summary_topic, 1)

    def _matrix(self):
        if self.cfg.get("matrix_float32_c_verified") is not True:
            raise ValueError("matrix layout/unit not verified")
        ch=positive_id(self.cfg.get("channel_id"))
        content,raw=self.client.request_response(f"/ISAPI/Thermal/channels/{ch}/thermometry/jpegPicWithAppendData?format=json",
                                               max_bytes=MAX_RESPONSE,timeout=self.cfg.get("request_timeout_s",2))
        matrix=decode_matrix(content,raw,ch)
        expected=(self.cfg.get("matrix_width",640),self.cfg.get("matrix_height",512))
        if any(type(v) is not int for v in expected) or (matrix["width"],matrix["height"])!=expected:
            raise ValueError("radiometric dimensions differ from verified sensor")
        return matrix

    def _publish_sample(self,sample):
        if self.pub is None:
            self.prepare_core()
        from std_msgs.msg import String
        msg=String();msg.data=json.dumps(sample,allow_nan=False);self.pub.publish(msg)
        if self.summary_pub is not None:
            summary = {"state": sample.get("data_status", sample.get("state")),
                       "received_at_ms": sample.get("received_at_ms"),
                       **{key: sample.get(key) for key in ("min_c", "max_c", "mean_c", "valid_pixels")}}
            if sample.get("error"):
                summary["error"] = sample["error"]
            msg=String();msg.data=json.dumps(summary,allow_nan=False);self.summary_pub.publish(msg)

    @staticmethod
    def _matrix_sample(m):
        stats=measure(m,0,0,m["width"],m["height"])
        status="invalid" if not stats["valid_pixels"] else "partial" if stats["valid_pixels"]!=stats["total_pixels"] else "fresh"
        return {"state":"ready","available":bool(stats["valid_pixels"]),"data_status":status,
                "schema":"lynx.thermal_matrix/1","width":m["width"],"height":m["height"],
                "encoding":"float32-le-base64","unit":"C","invalid_pixels":"nonfinite",
                "received_at_ms":m["received_at_ms"],"data":base64.b64encode(m["binary"]).decode("ascii"),**stats}

    def _stream_matrix(self):
        try:
            return self._matrix_sample(self._matrix())
        except (OSError,http.client.HTTPException,ValueError,TypeError,KeyError,RuntimeError,ImportError):
            return {"state":"error","available":False,"data_status":"unavailable","data":None,
                    "schema":"lynx.thermal_matrix/1","encoding":"float32-le-base64","unit":"C",
                    "width":None,"height":None,"min_c":None,"mean_c":None,"max_c":None,
                    "valid_pixels":0,"received_at_ms":int(time.time()*1000),
                    "error":"temperature source unavailable, invalid or unverified"}

    def _rules(self):
        if self.cfg.get("rules_celsius_verified") is not True:
            raise ValueError("rule unit not verified")
        sample=parse(self.client.request(path(self.cfg)))
        fresh=sum(r["frozen"] is False for r in sample["rules"])
        return {"state":"ready" if fresh else "waiting","received_at_ms":int(time.time()*1000),
                "available":bool(fresh),
                "data_status":"fresh" if fresh==len(sample["rules"]) else "partial" if fresh else "invalid",**sample}

    def dispatch(self,action,args):
        if action=="stop":return self.stop()
        if self.cfg.get("enabled") is not True:return {"state":"error","error":"disabled"}
        if action=="info":return self.info()
        if action=="start":
            frequency=self.cfg.get("frequency_hz",1)
            if (type(frequency) not in (int,float) or not math.isfinite(frequency)
                    or not 0<frequency<=1 or self.cfg.get("matrix_float32_c_verified") is not True):
                return {"state":"error","error":"verified matrix and frequency_hz in (0,1] required"}
            return self._open()
        with self._query_lock:
            try:
                if action in ("query","thermometry"):
                    return self._rules()
                if action not in ("matrix","point","region"):return None
                if action in ("point","region"):
                    x,y=args["x"],args["y"]
                    width,height=(1,1) if action=="point" else (args["width"],args["height"])
                    if (any(type(v) is not int for v in (x,y,width,height)) or min(x,y)<0
                            or min(width,height)<1 or x+width>self.cfg.get("matrix_width",640)
                            or y+height>self.cfg.get("matrix_height",512)):
                        raise ValueError("invalid thermal pixel region")
                m=self._matrix()
                result={"state":"ready","unit":"C","received_at_ms":m["received_at_ms"],
                        "width":m["width"],"height":m["height"]}
                if action=="matrix":
                    self._publish_sample(self._matrix_sample(m))
                    return {**result,"topic_out":self.get_tool()["topic_out"]}
                x,y=args["x"],args["y"]
                width,height=(1,1) if action=="point" else (args["width"],args["height"])
                stats=measure(m,x,y,width,height)
                status="invalid" if not stats["valid_pixels"] else "partial" if stats["valid_pixels"]!=stats["total_pixels"] else "fresh"
                return {**result,**stats,"data_status":status}
            except (OSError,http.client.HTTPException,ValueError,TypeError,KeyError,RuntimeError,ImportError):
                return {"state":"error","error":"temperature source unavailable, invalid or unverified"}


def build(nodes,namespace,cfg):
    return Thermometry(nodes,namespace,cfg)
