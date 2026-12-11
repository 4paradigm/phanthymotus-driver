"""Read-only vendor traversability and obstacle telemetry.

Do not conflate vendor occupancy/cost codes with safe/free space.
"""
import math, struct
from collections import Counter
from optional_stream import StreamCard,header

def costmap(msg):
    w,h=msg.info.width,msg.info.height
    if type(w) is not int or type(h) is not int or w<1 or h<1 or w*h>2_000_000 or len(msg.data)!=w*h:
        raise ValueError("bad costmap dimensions")
    res=float(msg.info.resolution)
    if not math.isfinite(res) or res<=0:raise ValueError("bad resolution")
    counts=Counter(int(v) for v in msg.data)
    if any(not -128<=v<=127 for v in counts):raise ValueError("bad raw grid value")
    return {**header(msg),"width":w,"height":h,"resolution_m":res,
            "raw_cost_counts":dict(sorted(counts.items())),
            "safe_to_move":None,"cost_semantics_verified":False},None

def cloud(msg):
    w,h,ps,rs=msg.width,msg.height,msg.point_step,msg.row_step
    if min(w,h,ps)<=0 or w*h>2_000_000 or rs<w*ps or len(msg.data)<rs*h:
        raise ValueError("bad cloud dimensions")
    fields={f.name:f for f in msg.fields}
    offsets=[]
    for axis in "xyz":
        f=fields[axis]
        if f.datatype!=7 or f.count!=1 or f.offset<0 or f.offset+4>ps:
            raise ValueError("invalid XYZ layout")
        offsets.append(f.offset)
    if len(set(offsets))!=3:raise ValueError("duplicate axis")
    raw=bytes(msg.data)
    fmt=">f" if msg.is_bigendian else "<f"
    stride=max(1,math.ceil(w*h/50000))
    sampled=valid=0
    for i in range(0,w*h,stride):
        base=(i//w)*rs+(i%w)*ps
        sampled+=1
        if all(math.isfinite(struct.unpack_from(fmt,raw,base+off)[0]) for off in offsets):valid+=1
    return {**header(msg),"declared_points":w*h,"sampled_points":sampled,"finite_sampled_points":valid,
            "safe_to_move":None,"geometry_semantics_verified":False},None

def status(msg):
    return {"state_raw":int(msg.state),"error_code_raw":int(msg.error_code),
            "safe_to_move":None,"meaning_verified":False},None

def code(msg):
    return {"code_raw":int(msg.data),"safe_to_move":None,"meaning_verified":False},None

def build(nodes,namespace,cfg):
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Int32
    from drdds.msg import StdStatus
    return StreamCard(nodes,namespace,"obstacle_state","Vendor planner/traversability summaries, not a safe-motion decision",cfg,
        [("costmap","/traversal_cost",OccupancyGrid,costmap),
         ("passable","/passable_area",PointCloud2,cloud),
         ("impassable","/impassable_area",PointCloud2,cloud),
         ("obstacles","/cloud_obs",PointCloud2,cloud),
         ("avoidance_status","/OOA_STATUS",StdStatus,status),
         ("passable_code","/passable_status_code",Int32,code)])
