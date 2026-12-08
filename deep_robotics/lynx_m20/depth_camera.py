import math,struct,zlib
from optional_stream import StreamCard,header
def convert(msg):
    enc=str(msg.encoding)
    spec={"16UC1":("H",2,1.),"32FC1":("f",4,1000.)}.get(enc)
    if spec is None:raise ValueError("unsupported depth encoding")
    fmt,size,scale=spec
    w,h,step=int(msg.width),int(msg.height),int(msg.step)
    if (w,h)!=(640,480) or step<w*size or len(msg.data)!=h*step:
        raise ValueError("Core depth renderer requires native 640x480; no invented resampling")
    raw=bytes(msg.data);endian=">" if msg.is_bigendian else "<"
    out=bytearray(w*h*2);n=0
    for y in range(h):
        for x in range(w):
            v=struct.unpack_from(endian+fmt,raw,y*step+x*size)[0]*scale
            mm=round(v) if math.isfinite(v) and 1<=v<=65535 else 0
            struct.pack_into("<H",out,2*(y*w+x),mm)
            n+=mm!=0
    return {**header(msg),"encoding":enc,"width":w,"height":h,"valid_pixels":n},zlib.compress(out,1)
def build(nodes,namespace,config):
    from sensor_msgs.msg import Image
    return StreamCard(nodes,namespace,"depth_camera","Optional 640x480 metric depth image; source hardware unverified",config,
        [("depth","/DEPTH_IMAGE",Image,convert)],"image/depth-zlib")
