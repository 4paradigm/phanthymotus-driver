"""Independent optional RTSP stream and native JPEG snapshot, no camera writes."""
import subprocess
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit

from common.vendor_runtime import action_schema, tool
from hikvision_client import Client, positive_id

MAX_FRAME = 8*1024*1024
SOF = {0xc0,0xc1,0xc2,0xc3,0xc5,0xc6,0xc7,0xc9,0xca,0xcb,0xcd,0xce,0xcf}


class Frames:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf.extend(chunk)
        out = []
        while True:
            start = self.buf.find(b"\xff\xd8")
            if start < 0:
                self.buf[:] = self.buf[-1:] if self.buf[-1:] == b"\xff" else b""
                break
            if start:
                del self.buf[:start]
            end = self.buf.find(b"\xff\xd9",2)
            if end < 0:
                if len(self.buf)>MAX_FRAME:
                    self.buf.clear()
                break
            frame = bytes(self.buf[:end+2])
            del self.buf[:end+2]
            if len(frame)<=MAX_FRAME:
                out.append(frame)
        return out


def jpeg_dimensions(raw):
    if not 4<=len(raw)<=MAX_FRAME or not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
        raise ValueError("invalid JPEG framing")
    i=2
    while i+4<=len(raw):
        if raw[i]!=255:
            break
        while i<len(raw) and raw[i]==255:
            i+=1
        if i>=len(raw):
            break
        marker=raw[i]
        i+=1
        if marker in (0xd9,0xda):
            break
        if marker==1 or 0xd0<=marker<=0xd7:
            continue
        if i+2>len(raw):
            break
        size=int.from_bytes(raw[i:i+2],"big")
        if size<2 or i+size>len(raw)-2:
            break
        if marker in SOF and size>=8:
            h=int.from_bytes(raw[i+3:i+5],"big")
            w=int.from_bytes(raw[i+5:i+7],"big")
            if 0<w<=8192 and 0<h<=8192 and w*h<=32_000_000:
                return w,h
            break
        i+=size
    raise ValueError("JPEG dimensions unavailable or invalid")


def argv(cfg):
    secret = Path(cfg["rtsp_url_file"])
    if not secret.is_absolute() or secret.parent!=Path("/run/secrets"):
        raise ValueError("RTSP URL must be in mounted secret file")
    url=secret.read_text().strip()
    p=urlsplit(url)
    if p.scheme!="rtsp" or not p.hostname or p.hostname!=cfg.get("host") or len(url)>2048:
        raise ValueError("invalid configured RTSP endpoint")
    return ["ffmpeg","-nostdin","-loglevel","error","-rtsp_transport","tcp","-timeout","3000000","-i",url,
            "-an","-vf","fps=5,scale=640:-2","-q:v","5","-f","image2pipe","-vcodec","mjpeg","pipe:1"]


class Camera:
    def __init__(self,nodes,namespace,name,cfg):
        self.nodes,self.name,self.cfg=nodes,name,cfg
        self.topic=f"/{namespace}/lynx_m20/{name}"
        self.snapshot_topic=self.topic+"/snapshot"
        self.lock=threading.RLock()
        self.lifecycle_lock=threading.RLock()
        self.process_lock=threading.Lock()
        self.cancel=threading.Event()
        self.proc=self.worker=self.pub=self.snapshot_pub=None
        self.count=0
        self.last=None
        self.error=None
        self.retries=0
        self.max_retries=3
        self.dimensions=None

    def get_tool(self):
        return tool(self.name,"sensor","Optional configured RTSP JPEG preview and native JPEG snapshot",
                    action_schema({"start":([], "Start independent video stream"),
                                   "stop":([], "Stop video stream"),
                                   "info":([], "Query frame status"),
                                   "snapshot":([], "Read native JPEG via verified ISAPI channel")},{}),
                    topic_out=[{"topic":self.topic,"format":"image/jpeg"},
                               {"topic":self.snapshot_topic,"format":"image/jpeg"}])

    def start(self):pass

    def prepare_core(self):
        # CoreBridge cannot add publishers after its child process starts.
        from sensor_msgs.msg import CompressedImage
        if self.pub is None:
            self.pub=self.nodes.core.create_publisher(CompressedImage,self.topic,2)
        if self.snapshot_pub is None:
            self.snapshot_pub=self.nodes.core.create_publisher(CompressedImage,self.snapshot_topic,2)

    def info(self):
        with self.lock:
            running=self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            age=time.monotonic()-self.last if self.last is not None else None
            return {"state":"running" if running else "idle","ready":running and age is not None and age<=3,
                    "frames":self.count,"last_frame_age_s":age,"error":self.error,"retries":self.retries,
                    "preview_dimensions":self.dimensions,"topic_out":self.get_tool()["topic_out"]}

    @staticmethod
    def _message(frame):
        from sensor_msgs.msg import CompressedImage
        msg=CompressedImage()
        msg.format="jpeg"
        msg.data=frame
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(time.time_ns(),1_000_000_000)
        return msg

    def _publish_snapshot(self,frame):
        from sensor_msgs.msg import CompressedImage
        if self.snapshot_pub is None:
            self.snapshot_pub=self.nodes.core.create_publisher(CompressedImage,self.snapshot_topic,2)
        self.snapshot_pub.publish(self._message(frame))

    def snapshot(self):
        if self.cfg.get("enabled") is not True:
            return {"state":"error","error":"disabled"}
        try:
            ch=positive_id(self.cfg.get("snapshot_channel_id"))
            frame=Client(self.cfg).request(f"/ISAPI/Streaming/channels/{ch}/picture",max_bytes=MAX_FRAME)
            w,h=jpeg_dimensions(frame)
            self._publish_snapshot(frame)
            return {"state":"ready","dimensions":[w,h],"received_at_ms":int(time.time()*1000),
                    "bytes":len(frame),"source":"native JPEG snapshot",
                    "topic_out":[{"topic":self.snapshot_topic,"format":"image/jpeg"}]}
        except (OSError,ValueError,KeyError,TypeError,ImportError,RuntimeError):
            return {"state":"error","error":"snapshot unavailable or invalid"}

    def _spawn(self):
        return subprocess.Popen(argv(self.cfg),stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)

    def _terminate(self,proc):
        if proc is None:
            return
        with self.process_lock:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=1)

    def _loop(self,process):
        while not self.cancel.is_set():
            parser=Frames()
            try:
                while not self.cancel.is_set():
                    chunk=process.stdout.read(65536)
                    if not chunk:
                        break
                    for frame in parser.feed(chunk):
                        if self.cancel.is_set():
                            break
                        try:
                            dimensions=jpeg_dimensions(frame)
                        except ValueError:
                            continue
                        self.pub.publish(self._message(frame))
                        with self.lock:
                            self.count+=1
                            self.last=time.monotonic()
                            self.dimensions=list(dimensions)
                            self.error=None
            except Exception:
                pass
            finally:
                self._terminate(process)
                if process.stdout:
                    process.stdout.close()
                with self.lock:
                    if self.proc is process:
                        self.proc=None
                    self.last=None
                    if not self.cancel.is_set():
                        self.error="RTSP stream ended or decoder unavailable"
            if self.cancel.is_set() or self.retries>=self.max_retries:
                break
            # At most three retries for this explicit start; stop interrupts backoff.
            self.retries+=1
            if self.cancel.wait(min(2**(self.retries-1),4)):
                break
            with self.lock:
                if self.cancel.is_set():
                    break
                try:
                    process=self._spawn()
                    self.proc=process
                except (OSError,ValueError,KeyError):
                    self.error="configured RTSP decoder unavailable"
                    break

    def _open(self):
        if self.info()["state"]=="running":
            return self.info()
        if self.cfg.get("enabled") is not True:
            return {"state":"error","error":"disabled"}
        stopped=self.stop()
        if stopped.get('state')=='error':return stopped
        try:
            if self.pub is None:
                self.prepare_core()
            with self.lock:
                self.cancel.clear()
                self.count=self.retries=0
                self.last=self.error=self.dimensions=None
                self.proc=self._spawn()
                self.worker=threading.Thread(target=self._loop,args=(self.proc,),daemon=True)
                self.worker.start()
        except (OSError,ValueError,KeyError,ImportError):
            return {"state":"error","error":"configured RTSP decoder unavailable"}
        return self.info()

    def stop(self):
        with self.lifecycle_lock:
            self.cancel.set()
            with self.lock:
                process,worker=self.proc,self.worker
            try:
                self._terminate(process)
            except (OSError,subprocess.TimeoutExpired):
                return {"state":"error","error":"RTSP process stop unconfirmed"}
            if worker:
                worker.join(3)
                if worker.is_alive():
                    return {"state":"error","error":"RTSP worker did not stop"}
            with self.lock:
                self.worker=self.proc=None
                self.last=None
            return self.info()

    def dispatch(self,action,args):
        if action=="info":
            return self.info()
        with self.lifecycle_lock:
            if action=="start":return self._open()
            if action=="stop":return self.stop()
            if action=="snapshot":return self.snapshot()
        return None
