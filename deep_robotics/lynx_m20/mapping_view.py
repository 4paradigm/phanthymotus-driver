import math,struct,json,time
from optional_stream import StreamCard,header
def convert(msg,pose):
    w,h,res=int(msg.info.width),int(msg.info.height),float(msg.info.resolution)
    if w<=0 or h<=0 or w*h>4000000 or not math.isfinite(res) or res<=0 or len(msg.data)!=w*h:
        raise ValueError("invalid occupancy grid")
    o=msg.info.origin;q=o.orientation
    if any(not math.isfinite(v) for v in (o.position.x,o.position.y,o.position.z,q.x,q.y,q.z,q.w)) or abs(q.x)>1e-3 or abs(q.y)>1e-3 or abs(q.z*q.z+q.w*q.w-1)>1e-3:
        raise ValueError("invalid planar map origin")
    yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
    occupied=sum(v>=50 for v in msg.data); stride=max(1,math.ceil(occupied/50000))
    pts=bytearray();n=0;seen=0
    for i,v in enumerate(msg.data):
        if v < 50:continue
        if seen%stride==0:
            x=(i%w+.5)*res;y=(i//w+.5)*res
            pts.extend(struct.pack("<fff",o.position.x+math.cos(yaw)*x-math.sin(yaw)*y,o.position.y+math.sin(yaw)*x+math.cos(yaw)*y,o.position.z));n+=1
        seen+=1
    meta={**header(msg),"point_count":n,"width":w,"height":h,"resolution":res,"pose_available":True}
    if pose is None or pose["frame_id"]!=meta["frame_id"]:
        raise ValueError("matching actual map-frame pose required")
    # #187 packet convention; only map coordinates, no robot position claim.
    j=json.dumps(meta).encode()
    return meta,struct.pack("<fffBI",pose["x"],pose["y"],-pose["yaw"],0x07,n)+pts+struct.pack("<I",len(j))+j
def build(nodes,namespace,config):
    from nav_msgs.msg import OccupancyGrid,Odometry
    cache={}
    def odom(msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)) or abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1)>0.01:
            raise ValueError("invalid odometry pose")
        sample={**header(msg),"x":float(p.x),"y":float(p.y),"yaw":math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
        cache["pose"]=(time.monotonic(),sample)
        return sample,None
    def grid(msg):
        entry=cache.get("pose")
        if entry is None or time.monotonic()-entry[0]>0.5:raise ValueError("fresh map pose required")
        stamp=header(msg)
        a=stamp["stamp_sec"]+stamp["stamp_nanosec"]/1e9
        b=entry[1]["stamp_sec"]+entry[1]["stamp_nanosec"]/1e9
        if a<=0 or b<=0 or abs(a-b)>0.5:raise ValueError("synchronized map pose required")
        return convert(msg,entry[1])
    card=StreamCard(nodes,namespace,"mapping_view","Local occupancy map with matching real odometry",config,
        [("odom","/ODOM",Odometry,odom),("local_map","/local_map",OccupancyGrid,grid)],"sensor/mapping")
    card.reset_converter=cache.clear
    return card
