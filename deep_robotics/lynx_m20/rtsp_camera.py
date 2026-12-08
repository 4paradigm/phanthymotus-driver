"""Optional RTSP to JPEG sensor using the company ffmpeg/CompressedImage path."""
import subprocess,threading,time
from pathlib import Path
from urllib.parse import urlsplit
from common.vendor_runtime import action_schema,tool
MAX_FRAME=8*1024*1024
class Frames:
    def __init__(self):self.buf=bytearray()
    def feed(self,chunk):
        self.buf.extend(chunk);out=[]
        while True:
            start=self.buf.find(b"\xff\xd8")
            if start<0:
                self.buf[:]=self.buf[-1:] if self.buf[-1:]==b"\xff" else b""
                break
            if start:del self.buf[:start]
            end=self.buf.find(b"\xff\xd9",2)
            if end<0:
                if len(self.buf)>MAX_FRAME:self.buf.clear()
                break
            frame=bytes(self.buf[:end+2]);del self.buf[:end+2]
            if len(frame)<=MAX_FRAME:out.append(frame)
        return out
def argv(cfg):
    secret=Path(cfg["rtsp_url_file"])
    if not secret.is_absolute() or secret.parent!=Path("/run/secrets"):raise ValueError("RTSP URL must be in mounted secret file")
    url=secret.read_text().strip()
    p=urlsplit(url)
    if p.scheme!="rtsp" or not p.hostname or p.hostname!=cfg.get("host") or len(url)>2048:
        raise ValueError("invalid configured RTSP endpoint")
    return ["ffmpeg","-nostdin","-loglevel","error","-rtsp_transport","tcp","-i",url,
        "-an","-vf","fps=5,scale=640:-2","-q:v","5","-f","image2pipe","-vcodec","mjpeg","pipe:1"]
class Camera:
    def __init__(self,nodes,namespace,name,cfg):
        self.nodes,self.name,self.cfg=nodes,name,cfg
        self.topic=f"/{namespace}/lynx_m20/{name}"
        self.lock=threading.RLock();self.cancel=threading.Event()
        self.proc=self.worker=self.pub=None
        self.count=0;self.last=None;self.error=None
    def get_tool(self):
        return tool(self.name,"sensor","Optional configured RTSP video converted to JPEG",action_schema({"start":([],"Start RTSP"),"stop":([],"Stop RTSP"),"info":([],"Query frame status")},{}),topic_out=[{"topic":self.topic,"format":"image/jpeg"}])
    def start(self):pass
    def info(self):
        running=self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
        age=time.monotonic()-self.last if self.last is not None else None
        return {"state":"running" if running else "idle","ready":running and age is not None and age<=3,
            "frames":self.count,"last_frame_age_s":age,"error":self.error,"topic_out":self.get_tool()["topic_out"]}
    def _loop(self,process):
        from sensor_msgs.msg import CompressedImage
        parser=Frames()
        try:
            while not self.cancel.is_set():
                chunk=process.stdout.read(65536)
                if not chunk:
                    if not self.cancel.is_set():self.error="RTSP stream ended"
                    break
                for frame in parser.feed(chunk):
                    if self.cancel.is_set():break
                    msg=CompressedImage();msg.format="jpeg";msg.data=frame
                    msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(time.time_ns(),1000000000)
                    self.pub.publish(msg);self.count+=1;self.last=time.monotonic()
        except Exception:
            if not self.cancel.is_set():self.error="RTSP decode or publish failed"
    def _open(self):
        if self.info()["state"]=="running":return self.info()
        if self.cfg.get("enabled") is not True:return {"state":"error","error":"disabled"}
        self.stop()
        try:
            from sensor_msgs.msg import CompressedImage
            if self.pub is None:self.pub=self.nodes.core.create_publisher(CompressedImage,self.topic,2)
            self.proc=subprocess.Popen(argv(self.cfg),stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
        except (OSError,ValueError,KeyError,ImportError):
            return {"state":"error","error":"configured RTSP decoder unavailable"}
        self.cancel.clear();self.count=0;self.last=None;self.error=None
        self.worker=threading.Thread(target=self._loop,args=(self.proc,),daemon=True);self.worker.start()
        return self.info()
    def stop(self):
        with self.lock:
            self.cancel.set()
            if self.proc:
                if self.proc.poll() is None:
                    self.proc.terminate()
                    try:self.proc.wait(timeout=1)
                    except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait(timeout=1)
                if self.worker:
                    self.worker.join(2)
                    if self.worker.is_alive():raise RuntimeError("RTSP worker did not stop")
                if self.proc.stdout:self.proc.stdout.close()
            self.worker=self.proc=None;self.last=None
            return self.info()
    def dispatch(self,action,args):
        with self.lock:
            if action=="start":return self._open()
            if action=="stop":return self.stop()
            if action=="info":return self.info()
        return None
