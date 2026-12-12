"""Opt-in PTZ actuator: bounded device-timed motion, explicit stop, no assumed completion."""
import math
import time
import threading
from xml.etree import ElementTree as ET
from hikvision_client import Client,positive_id,parse_xml,local_name
from common.vendor_runtime import action_schema,tool

AXES=("pan","tilt","zoom")
ABS={"pan":"azimuth","tilt":"elevation","zoom":"absoluteZoom"}


def response_ok(raw):
    root=parse_xml(raw,"ResponseStatus")
    fields={}
    for n in root:
        name=local_name(n.tag)
        if name in fields: raise ValueError("duplicate response field")
        fields[name]=n.text
    sub=fields.get("subStatusCode","ok")
    if fields.get("statusCode") not in ("0","1") or not isinstance(sub,str) or sub.lower()!="ok":
        raise ValueError("device rejected PTZ command")


def xml(root, fields, duration=None):
    node=ET.Element(root,{"version":"2.0","xmlns":"http://www.isapi.org/ver20/XMLSchema"})
    for key,value in fields.items():
        ET.SubElement(node,key).text=str(value)
    if duration is not None:
        ET.SubElement(ET.SubElement(node,"Momentary"),"duration").text=str(duration)
    return ET.tostring(node,encoding="utf-8")


def finite(value):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError("finite numeric value required")
    return float(value)


class PTZControl:
    def __init__(self,cfg,client=None):
        self.cfg,self.client=cfg,client or Client(cfg)
        self.lock=threading.RLock()
        self.stop_unconfirmed=False
        self.stop_event=threading.Event()

    def get_tool(self):
        schema=action_schema({
            "move":(["pan","tilt","zoom","duration_ms","confirm"],"Bounded relative PTZ speed pulse"),
            "zoom":(["zoom","duration_ms","confirm"],"Bounded zoom pulse"),
            "move_to":(["pan","tilt","zoom","confirm"],"AbsoluteEx target in verified native units"),
            "stopmotion":([],"Explicit zero velocity stop; not proof of physical stop")
        },{**{k:{"type":"number"} for k in AXES},
           "duration_ms":{"type":"integer","minimum":100,"maximum":1000,"default":200},
           "confirm":{"type":"boolean"}})
        schema["x-is-dangerous"]=True
        schema["x-resource"]=["ptz"]
        return tool("ptz","actuator","Verified, bounded cloud gimbal controls; feedback via ptz_state",schema)

    def start(self):pass

    def _allowed(self):
        return all(self.cfg.get(k) is True for k in ("enabled","allow_control","exclusive_control_verified"))

    def _base(self):
        return f"/ISAPI/PTZCtrl/channels/{positive_id(self.cfg.get('channel_id'))}"

    def _put(self,suffix,body):
        response_ok(self.client.request(self._base()+suffix,method="PUT",data=body))

    def _zero(self):
        try:
            self._put("/continuous",xml("PTZData",dict.fromkeys(AXES,0)))
            self.stop_unconfirmed=False
            return True
        except (OSError,ValueError,TypeError,KeyError,RuntimeError):
            self.stop_unconfirmed=True
            return False

    def stop(self):
        # Signal before acquiring the command lock: an active bounded pulse
        # wakes, sends its zero command in finally, then this call confirms it.
        self.stop_event.set()
        with self.lock:
            if not self._allowed():
                return {"state":"idle","physical_confirmed":False}
            ok=self._zero()
            return {"state":"idle" if ok else "error","stop_acknowledged":ok,
                    "physical_confirmed":False}

    def _relative(self,action,args):
        if self.cfg.get("momentary_verified") is not True:
            raise ValueError("device timed motion/stop not verified")
        limit=self.cfg.get("speed_limit")
        if type(limit) is not int or not 1<=limit<=20:
            raise ValueError("invalid verified speed limit")
        values={}
        for key in AXES:
            v=0 if action=="zoom" and key!="zoom" else args.get(key,0)
            if type(v) is not int or abs(v)>limit:
                raise ValueError("speed outside verified limit")
            values[key]=v
        duration=args.get("duration_ms",200)
        if type(duration) is not int or not 100<=duration<=1000 or not any(values.values()):
            raise ValueError("invalid bounded pulse")
        accepted=False
        try:
            self._put("/momentary",xml("PTZData",values,duration))
            accepted=True
            self.stop_event.wait(duration/1000)
        finally:
            stopped=self._zero()
        return {"state":"accepted" if accepted and stopped else "error","stop_acknowledged":stopped,
                "physical_confirmed":False,"feedback_confirmed":False}

    def _absolute(self,args):
        if self.cfg.get("absolute_stop_verified") is not True:
            raise ValueError("absolute stop and installation clearance unverified")
        target={native:finite(args[k]) for k,native in ABS.items()}
        limits=self.cfg.get("absolute_limits",{})
        for k,v in target.items():
            low,high=limits[k]
            if not finite(low)<=v<=finite(high):
                raise ValueError("outside installation limits")
        cap=parse_xml(self.client.request(self._base()+"/absoluteEx/capabilities"),"PTZAbsoluteEx")
        fields={local_name(n.tag):n for n in cap}
        for k,v in target.items():
            n=fields[k]
            if not finite(float(n.attrib["min"]))<=v<=finite(float(n.attrib["max"])):
                raise ValueError("outside live device capability")
        observed=False
        accepted=False
        try:
            self._put("/absoluteEx",xml("PTZAbsoluteEx",target))
            accepted=True
            deadline=time.monotonic()+2
            while time.monotonic()<deadline and not self.stop_event.is_set():
                pos=parse_xml(self.client.request(self._base()+"/absoluteEx"),"PTZAbsoluteEx")
                fields={local_name(n.tag):n.text for n in pos}
                if all(abs(finite(float(fields[k]))-v)<=0.1 for k,v in target.items()):
                    observed=True
                    break
                self.stop_event.wait(0.1)
        finally:
            stopped=self._zero()
        return {"state":"accepted" if accepted and observed and stopped else "error",
                "feedback_confirmed":observed,"stop_acknowledged":stopped,"physical_confirmed":False,
                "confirmation_scope":"reported native target only"}

    def dispatch(self,action,args):
        if action in ("info","start"):
            return {"state":"ready" if self._allowed() and not self.stop_unconfirmed else "error",
                    "allow_control":self._allowed(),"stop_unconfirmed":self.stop_unconfirmed}
        if action in ("stop","stopmotion"):
            return self.stop()
        if action not in ("move","zoom","move_to"):
            return None
        with self.lock:
            if not self._allowed() or self.stop_unconfirmed or args.get("confirm") is not True:
                return {"state":"error","error":"control not authorized or stop unconfirmed"}
            try:
                self.stop_event.clear()
                return self._absolute(args) if action=="move_to" else self._relative(action,args)
            except (OSError,ValueError,TypeError,KeyError,RuntimeError):
                return {"state":"error","error":"invalid request or device failure",
                        "stop_unconfirmed":self.stop_unconfirmed,"physical_confirmed":False}


def build(nodes,namespace,cfg):
    return PTZControl(cfg)
