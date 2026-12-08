from optional_stream import StreamCard, header, finite
def pose(msg):
    p,q=msg.pose.position,msg.pose.orientation
    return {**header(msg),**{"position_"+k:finite(getattr(p,k)) for k in "xyz"},
        **{"orientation_"+k:finite(getattr(q,k)) for k in "xyzw"}},None
def status(msg):
    return {"raw_status":int(msg.value)},None
def build(nodes,namespace,config):
    from geometry_msgs.msg import PoseStamped
    from drdds.msg import StdMsgInt32
    return StreamCard(nodes,namespace,"uwb_follow","Optional UWB telemetry only; no movement command",config,
        [("pose","/UWB_FOLLOW",PoseStamped,pose),("online","/UWB_ONLINE",StdMsgInt32,status),("lost","/UWB_ODOM_LOST",StdMsgInt32,status)])
