"""Opt-in PTZ actuator: bounded device-timed motion, explicit stop, no assumed completion."""
import math
import time
import threading
from xml.etree import ElementTree as ET
from hikvision_client import Client,positive_id,parse_xml,local_name
from common.vendor_runtime import action_schema,tool

AXES=("pan","tilt","zoom")
ABS={"pan":"azimuth","tilt":"elevation","zoom":"absoluteZoom"}


def parse_status(raw):
    root = parse_xml(raw, "PTZStatus")
    values = {}
    for node in root.iter():
        name = local_name(node.tag)
        if name in ABS.values():
            if name in values:
                raise ValueError("duplicate PTZ status field")
            try:
                values[name] = float(node.text)
            except (TypeError, ValueError) as exc:
                raise ValueError("invalid PTZ status field") from exc
    if set(values) != set(ABS.values()) or not all(math.isfinite(value) for value in values.values()):
        raise ValueError("incomplete or non-finite PTZ status")
    return values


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
        self.cfg,self.client=dict(cfg),client or Client(cfg)
        self.lock=threading.RLock()
        self.state_lock=threading.Lock()
        self.stop_unconfirmed=False
        self.stop_event=threading.Event()
        self.stopping=False
        self.active=False

    def get_tool(self):
        schema=action_schema({
            "info":([],"Report authorization without device I/O"),
            "start":([],"Prepare lifecycle without moving"),
            "stop":([],"Stop this Card's active command"),
            "move":(["pan","tilt","zoom","duration_ms","confirm"],"Bounded relative PTZ speed pulse"),
            "zoom":(["zoom","duration_ms","confirm"],"Bounded zoom pulse"),
            "move_to":(["pan","tilt","zoom","confirm"],"AbsoluteEx target in verified native units"),
            "stopmotion":([],"Explicit zero velocity stop; not proof of physical stop")
        },{**{k:{"type":"number"} for k in AXES},
           "duration_ms":{"type":"integer","minimum":100,"maximum":1000,"default":200},
           "confirm":{"type":"boolean"}})
        schema["x-is-dangerous"]=True
        schema["x-resource"]=["ptz"]
        return tool("ptz","actuator","Verified, bounded cloud gimbal controls with internal device feedback",schema)

    def start(self):pass

    def _allowed(self):
        return all(self.cfg.get(k) is True for k in
                   ("enabled","allow_control","exclusive_control_verified","installation_clearance_verified"))

    def _timeout(self):
        value=self.cfg.get("request_timeout_s",.5)
        if type(value) not in (int,float) or not math.isfinite(value) or not .1<=value<=1:
            raise ValueError("request timeout must be in [0.1,1] seconds")
        return value

    def _get(self,suffix,timeout=None):
        return self.client.request(self._base()+suffix,max_bytes=65536,
                                   timeout=self._timeout() if timeout is None else min(self._timeout(),timeout))

    def _base(self):
        return f"/ISAPI/PTZCtrl/channels/{positive_id(self.cfg.get('channel_id'))}"

    def _status(self):
        return parse_status(self._get("/status"))

    def _put(self,suffix,body):
        response_ok(self.client.request(self._base()+suffix,method="PUT",data=body,
                                       max_bytes=65536,timeout=self._timeout()))

    def _zero(self):
        try:
            self._put("/continuous",xml("PTZData",dict.fromkeys(AXES,0)))
            self.stop_unconfirmed=False
            return True
        except (OSError,ValueError,TypeError,KeyError,RuntimeError):
            self.stop_unconfirmed=True
            return False

    def stop(self,explicit=False):
        # Signal before acquiring the command lock: an active bounded pulse
        # wakes, sends its zero command in finally, then this call confirms it.
        with self.state_lock:
            self.stopping=True
            self.stop_event.set()
            needs_stop=self.active or self.stop_unconfirmed or (explicit and self._allowed())
        if not self.lock.acquire(timeout=3):
            self.stop_unconfirmed=True
            return {"state":"error","stop_acknowledged":False,"physical_confirmed":False,
                    "error":"command still stopping"}
        try:
            ok=self._zero() if needs_stop else True
            return {"state":"idle" if ok else "error","stop_acknowledged":ok if needs_stop else None,
                    "physical_confirmed":False}
        finally:
            self.lock.release()
            with self.state_lock:
                self.stopping=False

    def _relative(self,action,args):
        if self.cfg.get("momentary_verified") is not True:
            raise ValueError("device timed motion/stop not verified")
        limit=self.cfg.get("speed_limit")
        if type(limit) is not int or not 1<=limit<=20:
            raise ValueError("invalid verified speed limit")
        values={}
        if action=="zoom" and any(args.get(k,0)!=0 for k in ("pan","tilt")):
            raise ValueError("zoom action cannot pan or tilt")
        for key in AXES:
            v=0 if action=="zoom" and key!="zoom" else args.get(key,0)
            if type(v) is not int or abs(v)>limit:
                raise ValueError("speed outside verified limit")
            values[key]=v
        duration=args.get("duration_ms",200)
        if type(duration) is not int or not 100<=duration<=1000 or not any(values.values()):
            raise ValueError("invalid bounded pulse")
        self._status()
        accepted=False
        interrupted=False
        try:
            if self.stop_event.is_set():
                raise ValueError("command cancelled")
            self.active=True
            self._put("/momentary",xml("PTZData",values,duration))
            accepted=True
            interrupted=self.stop_event.wait(duration/1000)
        finally:
            stopped=self._zero()
            self.active=False
        return {"state":"accepted" if accepted and stopped and not interrupted else "error","stop_acknowledged":stopped,
                "interrupted":interrupted,
                "physical_confirmed":False,"feedback_confirmed":False}

    def _absolute(self,args):
        if self.cfg.get("absolute_stop_verified") is not True:
            raise ValueError("absolute stop and installation clearance unverified")
        target={native:finite(args[k]) for k,native in ABS.items()}
        limits=self.cfg.get("absolute_limits",{})
        for k,v in target.items():
            low,high=limits[k]
            if not finite(low)<finite(high) or not low<=v<=high:
                raise ValueError("outside installation limits")
        self._status()
        deadline=time.monotonic()+2
        cap=parse_xml(self._get("/absoluteEx/capabilities"),"PTZAbsoluteEx")
        fields={}
        for node in cap:
            key=local_name(node.tag)
            if key in fields:
                raise ValueError("duplicate capability")
            fields[key]=node
        for k,v in target.items():
            n=fields[k]
            if not finite(float(n.attrib["min"]))<=v<=finite(float(n.attrib["max"])):
                raise ValueError("outside live device capability")
        observed=False
        accepted=False
        try:
            if self.stop_event.is_set() or time.monotonic()>=deadline:
                raise ValueError("command cancelled or timed out")
            self.active=True
            self._put("/absoluteEx",xml("PTZAbsoluteEx",target))
            accepted=True
            while time.monotonic()<deadline and not self.stop_event.is_set():
                pos=parse_xml(self._get("/absoluteEx",max(.001,deadline-time.monotonic())),"PTZAbsoluteEx")
                fields={}
                for node in pos:
                    key=local_name(node.tag)
                    if key in fields:
                        raise ValueError("duplicate position")
                    fields[key]=node.text
                if all(abs(finite(float(fields[k]))-v)<=0.1 for k,v in target.items()):
                    observed=time.monotonic()<=deadline and not self.stop_event.is_set()
                    break
                self.stop_event.wait(0.1)
        finally:
            stopped=self._zero()
            self.active=False
        return {"state":"accepted" if accepted and observed and stopped else "error",
                "feedback_confirmed":observed,"stop_acknowledged":stopped,"physical_confirmed":False,
                "confirmation_scope":"reported native target only"}

    def dispatch(self,action,args):
        if action in ("info","start"):
            return {"state":"ready" if not self.stop_unconfirmed else "error",
                    "allow_control":self._allowed(),"stop_unconfirmed":self.stop_unconfirmed}
        if action in ("stop","stopmotion"):
            return self.stop(explicit=action=="stopmotion")
        if action not in ("move","zoom","move_to"):
            return None
        if not self.lock.acquire(blocking=False):
            return {"state":"error","error":"another PTZ command is active"}
        try:
            with self.state_lock:
                if self.stopping or not self._allowed() or self.stop_unconfirmed or args.get("confirm") is not True:
                    return {"state":"error","error":"control not authorized or stop unconfirmed"}
                self.stop_event.clear()
            if any(key not in (*AXES,"confirm","duration_ms","_tool_name") for key in args):
                return {"state":"error","error":"control not authorized or stop unconfirmed"}
            try:
                self._timeout()
                return self._absolute(args) if action=="move_to" else self._relative(action,args)
            except (OSError,ValueError,TypeError,KeyError,RuntimeError,OverflowError):
                return {"state":"error","error":"invalid request or device failure",
                        "stop_unconfirmed":self.stop_unconfirmed,"physical_confirmed":False}
        finally:
            self.lock.release()


def build(nodes,namespace,cfg):
    return PTZControl(cfg)
