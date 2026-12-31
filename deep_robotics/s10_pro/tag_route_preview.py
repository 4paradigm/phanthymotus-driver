import time, math, io, numpy as np, rclpy, yaml
from PIL import Image
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from deep_robotics.s10_pro.tag_planner import route
def sample():
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node=rclpy.create_node('s10_route_preview', context=context)
    executor.add_node(node)
    odom,cloud=[],[]
    def append(buf,m):
        buf.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,time.monotonic(),m))
        del buf[:-30]
    node.create_subscription(Odometry,'/ODOM',lambda m:append(odom,m),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/NAV_POINTS',lambda m:append(cloud,m),qos_profile_sensor_data)
    end=time.monotonic()+10
    try:
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.1)
            if len(cloud)<2 or not odom:continue
            t,rc,msg=cloud[-1]
            ts,ro,o=min(odom,key=lambda a:abs(a[0]-t))
            if abs(ts-t)<.08 and time.monotonic()-min(ro,rc)<.25:
                assert msg.header.frame_id=='base_link' and o.header.frame_id=='map'
                return o.pose.pose,msg
        raise RuntimeError('no synchronized sample')
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
def preview(ctl, name, tag, speed=.3):
    """Read-only snapshot. Never issue a chassis command."""
    def fetch(file):
        actual,raw=ctl.saved_grid(name,file)
        assert actual==name
        return raw
    grid=np.flipud(np.array(Image.open(io.BytesIO(fetch('occ_grid.pgm')))))
    meta=yaml.safe_load(fetch('occ_grid.yaml'))
    x0,y0,a=meta['origin']
    assert abs(a)<1e-5 and not meta.get('negate',0)
    res=float(meta['resolution'])
    pose = ctl._location_info("get_pose")
    if not pose.get("ok") or pose.get("map") != name:
        raise ValueError("MAP_OR_POSE_CHANGED")
    o,m=sample()
    x,y=o.position.x,o.position.y
    q=o.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))
    if math.hypot(x-pose['pose']['x'],y-pose['pose']['y']) >= .15:
        raise ValueError('ODOM_MISMATCH')
    fields={f.name:f.offset for f in m.fields if f.datatype==7}
    assert not m.is_bigendian
    px,py=[np.ndarray((m.height,m.width),'<f4',buffer=m.data,offset=fields[k],strides=(m.row_step,m.point_step)).ravel() for k in ('x','y')]
    mask=np.isfinite(px)&np.isfinite(py)&(np.hypot(px,py)>.45)
    assert mask.any()
    obstacles=list(zip(x+px[mask]*math.cos(yaw)-py[mask]*math.sin(yaw),y+px[mask]*math.sin(yaw)+py[mask]*math.cos(yaw)))
    blocked=grid<=(1-float(meta.get('free_thresh',.196)))*255
    static = blocked.copy()
    for u,v in obstacles:
        i,j=math.floor((u-x0)/res),math.floor((v-y0)/res)
        if 0<=i<grid.shape[1] and 0<=j<grid.shape[0]:blocked[j,i]=True
    r=math.ceil(.48/res)
    integral=np.pad(blocked,((r+1,r),(r+1,r)),constant_values=True).cumsum(0,dtype='i4').cumsum(1,dtype='i4')
    w=2*r+1
    safe=(integral[w:,w:]+integral[:-w,:-w]-integral[w:,:-w]-integral[:-w,w:])==0
    start=(round(x*10),round(y*10))
    goal=(round(tag['x']*10),round(tag['y']*10))
    free=set()
    for i in range(min(start[0],goal[0])-65,max(start[0],goal[0])+66):
        for j in range(min(start[1],goal[1])-65,max(start[1],goal[1])+66):
            u,v=math.floor((i*.1-x0)/res),math.floor((j*.1-y0)/res)
            if 0<=v<safe.shape[0] and 0<=u<safe.shape[1] and safe[v,u]:free.add((i,j))
    path = route(free, start, goal)
    def reason(cell):
        u,v = (math.floor((cell[0]*.1-x0)/res), math.floor((cell[1]*.1-y0)/res))
        if not (r <= u < grid.shape[1]-r and r <= v < grid.shape[0]-r):
            return "GRID_EDGE"
        region = np.s_[v-r:v+r+1, u-r:u+r+1]
        if static[region].any():
            return "STATIC_OR_UNKNOWN"
        return "LIVE_POINTS" if blocked[region].any() else "CLEAR"
    result = dict(preview_only=True, motion_enabled=False, map=name, route_nodes=len(path),
                  start_check=reason(start), target_check=reason(goal), lidar_points=int(m.width))
    if not path:
        return dict(result, ok=False, code="BLOCKED")
    from deep_robotics.s10_pro.tag_velocity import TagVelocity
    from deep_robotics.s10_pro.tag_planner import Tracker
    import time

    class PreviewPort:
        def send_until(self, v, w, deadline):
            result.update(first_v_m_s=round(v, 4), first_yaw_rad_s=round(w, 4))
            return time.monotonic() < deadline

        def stop(self):
            pass

    tracker = Tracker((tag["x"], tag["y"], math.radians(tag["yaw_degrees"])), speed)
    state, v, w = tracker.step((x, y, yaw), free)
    adapter = TagVelocity(None, PreviewPort())
    try:
        adapter.twist(v, w, .2)
    finally:
        adapter.stop()
    return dict(result, ok=True, code="PREVIEW_ONLY", simulated_state=state,
                route_m=[[i/10, j/10] for i,j in path[::max(1,len(path)//20)]])
