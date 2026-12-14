"""Optional M20 read-only stream adapter. No ROS imports at module import time."""
from __future__ import annotations
import json
import math
import threading
import time
from common.vendor_runtime import tool, action_schema

def finite(value):
    v=float(value)
    return v if math.isfinite(v) else None

def header(msg):
    h=msg.header
    return {"frame_id":str(h.frame_id),"stamp_sec":int(h.stamp.sec),"stamp_nanosec":int(h.stamp.nanosec)}

def imu_sample(msg):
    result=header(msg)
    for field, prefix, axes, cov in [
        ("orientation","quat","xyzw","orientation_covariance"),
        ("angular_velocity","gyro","xyz","angular_velocity_covariance"),
        ("linear_acceleration","acc","xyz","linear_acceleration_covariance")]:
        data=getattr(msg,field)
        valid=not (len(getattr(msg,cov)) and getattr(msg,cov)[0]<0)
        for axis in axes:
            result[prefix+"_"+axis]=finite(getattr(data,axis)) if valid else None
    return result

class StreamCard:
    """One owner for subscription generation, sample freshness and output."""
    def __init__(self,nodes,namespace,name,description,config,sources,output_format="data/json",publisher=None):
        self.nodes=nodes
        self.name=name
        self.description=description
        self.config=config
        self.sources=sources
        self.format=output_format
        self.topic=f"/{namespace}/lynx_m20/{name}"
        self.lock=threading.RLock()
        self.subs=[]
        self.pub=publisher
        self.running=False
        self.generation=0
        self.samples={}
        self.last={}
        self.error=None

    def get_tool(self):
        return tool(self.name,"sensor",self.description,action_schema(
            {"start":([],"Start read-only stream"),"stop":([],"Stop stream"),"info":([],"Read status and freshness")},{}),
            topic_out=[{"topic":self.topic,"format":self.format}])

    def start(self):
        pass

    def info(self):
        now=time.monotonic()
        channels={}
        for lane,_,_,_ in self.sources:
            entry=self.samples.get(lane)
            fresh=self.running and entry is not None and now-entry[0]<=3
            channels[lane]={"fresh":fresh,"age_s":round(now-entry[0],3) if entry else None,
                            "sample":entry[1] if fresh else None}
        return {"state":"running" if self.running else "idle","ready":any(v["fresh"] for v in channels.values()),
                "channels":channels,"error":self.error,"topic_out":self.get_tool()["topic_out"]}

    def _receive(self,generation,lane,convert,msg):
        with self.lock:
            if not self.running or generation!=self.generation: return
            now=time.monotonic()
            if now-self.last.get(lane,-1e9)<0.1: return
            self.last[lane]=now
            try:
                sample,payload=convert(msg)
                self.samples[lane]=(now,sample)
                self.error=None
                if self.format=="data/json":
                    from std_msgs.msg import String
                    output=String()
                    data={"source":lane,"received_at":time.time(),**sample}
                    output.data=json.dumps(data,allow_nan=False)
                else:
                    if payload is None: return
                    if self.format.startswith("image/"):
                        from sensor_msgs.msg import CompressedImage
                        output=CompressedImage()
                        output.header=msg.header
                        output.format="16UC1; compressedDepth zlib"
                        output.data=bytes(payload)
                    else:
                        from std_msgs.msg import UInt8MultiArray
                        output=UInt8MultiArray()
                        output.data=bytes(payload)
                self.pub.publish(output)
            except Exception as exc:
                self.samples.pop(lane,None)
                self.error=type(exc).__name__

    def _open(self):
        with self.lock:
            if self.running: return self.info()
            if self.config.get("enabled") is not True:
                return {"state":"error","error":"optional card disabled; verify source and explicitly enable"}
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String, UInt8MultiArray
            if self.pub is None:
                msg_cls=String if self.format=="data/json" else UInt8MultiArray
                if self.format.startswith("image/"):
                    from sensor_msgs.msg import CompressedImage
                    msg_cls=CompressedImage
                self.pub=self.nodes.core.create_publisher(msg_cls,self.topic,4)
            self.generation+=1
            generation=self.generation
            self.samples.clear();self.last.clear();self.error=None
            reset=getattr(self,"reset_converter",None)
            if reset: reset()
            try:
                for lane,topic,msg_type,convert in self.sources:
                    sub=self.nodes.robot.create_subscription(msg_type,topic,
                        lambda msg,lane=lane,convert=convert:self._receive(generation,lane,convert,msg),qos_profile_sensor_data)
                    self.subs.append(sub)
                self.running=True
            except Exception:
                self.stop()
                raise
            return self.info()

    def stop(self):
        with self.lock:
            self.running=False
            self.generation+=1
            for sub in self.subs: self.nodes.robot.destroy_subscription(sub)
            self.subs.clear();self.samples.clear();self.last.clear()
            return self.info()

    def dispatch(self,action,args):
        with self.lock:
            if action=="start":return self._open()
            if action=="stop":return self.stop()
            if action in ("info",self.name):return self.info()
        return None
