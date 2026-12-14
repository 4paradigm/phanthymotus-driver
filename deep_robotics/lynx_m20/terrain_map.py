import math,struct
from optional_stream import StreamCard,header
def convert(msg):
    fields={f.name:f for f in msg.fields}
    offsets=[]
    for axis in "xyz":
        f=fields[axis]
        if f.datatype!=7 or f.count!=1 or f.offset<0 or f.offset+4>msg.point_step:
            raise ValueError("unsupported XYZ layout")
        offsets.append(f.offset)
    w,h,ps,rs=msg.width,msg.height,msg.point_step,msg.row_step
    if min(w,h,ps)<=0 or w*h>2000000 or rs<w*ps or len(msg.data)<rs*h:raise ValueError("invalid cloud")
    raw=bytes(msg.data); endian=">" if msg.is_bigendian else "<"
    result=bytearray();n=0;stride=max(1,math.ceil(w*h/50000))
    for i in range(0,w*h,stride):
        base=(i//w)*rs+(i%w)*ps
        x,y,z=(struct.unpack_from(endian+"f",raw,base+o)[0] for o in offsets)
        if all(math.isfinite(v) for v in (x,y,z)):
            result.extend(struct.pack("<fff",-x,y,-z));n+=1
    return {**header(msg),"point_count":n},struct.pack("<II",12,n)+result
def build(nodes,namespace,config):
    from sensor_msgs.msg import PointCloud2
    return StreamCard(nodes,namespace,"terrain_map","Optional height-map cloud; not a traversability guarantee",config,
        [("height","/height_map",PointCloud2,convert)],"sensor/pointcloud")
