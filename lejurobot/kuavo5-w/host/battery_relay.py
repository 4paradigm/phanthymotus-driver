#!/usr/bin/env python3
"""Read chassis battery and sensor telemetry without installing the chassis SDK.

Use the exact observed type+MD5 pair, bounded TCPROS definitions and frames.
Publishes battery and allowlisted sensors, plus exclusive fresh odometry feedback
required by the factory controller. Never publishes actuator commands.
"""
import json
import math
import threading
import multiprocessing
import queue
import os
import socket
import time
import io
from urllib.parse import urlsplit

SCHEMAS = {
    '/battery': ('leju_mobile_base_msgs/Battery', '194127313f3eab30becb94a79e4c5562'),
    '/jaten_behavior_manager/out/leju/battery': ('jaten_msgs/leju_battery', '29a3d6075735cfbefd0218e8a3a12e0d'),
    '/jaten_behavior_manager/out/leju/small_battery': ('jaten_msgs/leju_battery', '29a3d6075735cfbefd0218e8a3a12e0d'),
}
FIELDS = ('voltage', 'current', 'percentage', 'temperature', 'status', 'time_remaining', 'health', 'battery_door_di')

# Source, telemetry-only destination, standard type, verified publisher,
# maximum read rate, maximum serialized frame. No actuator topic is relayed.
TELEMETRY = (
    ('/scan','/motus/kuavo5w/chassis/scan','LaserScan','/free_lidar_node',10.,262144),
    ('/odom','/motus/kuavo5w/chassis/odom','Odometry','/ukf_odom',50.,65536),
    ('/move_base/amcl_pose','/motus/kuavo5w/chassis/amcl_pose','PoseWithCovarianceStamped','/leju_node',10.,65536),
    ('/imu','/motus/kuavo5w/chassis/imu','Imu','/openzen_sensor_node',50.,65536),
    ('/camera_1/color/image_raw/compressed','/camera_1/color/image_raw/compressed','CompressedImage','/camera_left',15.,1500000),
    ('/camera_2/color/image_raw/compressed','/camera_2/color/image_raw/compressed','CompressedImage','/camera_right',15.,1500000),
    ('/camera_1/color/camera_info','/camera_1/color/camera_info','CameraInfo','/camera_left',1.,65536),
    ('/camera_2/color/camera_info','/camera_2/color/camera_info','CameraInfo','/camera_right',1.,65536),
)


def telemetry_types():
    from sensor_msgs.msg import LaserScan, Imu, CompressedImage, CameraInfo
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped
    return {cls.__name__:cls for cls in (LaserScan,Imu,CompressedImage,CameraInfo,Odometry,PoseWithCovarianceStamped)}


def telemetry_frame(spec, message, now, previous):
    source,destination,kind,owner,rate,limit=spec
    if (message._connection_header or {}).get('callerid') != owner:
        return None
    if now-previous.get(source,float('-inf')) < 1./rate:
        return None
    stream=io.BytesIO();message.serialize(stream);data=stream.getvalue()
    if len(data)>limit:
        return None
    previous[source]=now
    return (source,now,data)


def controller_odom_valid(message, now):
    """Only original fresh body-frame odometry can feed the vendor controller."""
    if (message.header.frame_id != 'odom' or message.child_frame_id not in ('base_link','base_footprint')
            or not 0 <= now-message.header.stamp.to_sec() <= .3):
        return False
    p,q,t=message.pose.pose.position,message.pose.pose.orientation,message.twist.twist
    values=(p.x,p.y,p.z,q.x,q.y,q.z,q.w,t.linear.x,t.linear.y,t.angular.z)
    return (all(math.isfinite(v) for v in values)
            and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.) <= .05)


def controller_odom_owner(publishers, own_name):
    return set(dict(publishers).get('/odom',[])) <= {own_name}


def laser_mount_packet(x, y, z, qx, qy, qz, qw, *, child_frame='laser', max_tilt_rad=0.05):
    """Build a verified `motus.scan_mount/1` packet from a chassis `base_link -> laser` TF."""
    vals = [x, y, z, qx, qy, qz, qw]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in vals):
        raise ValueError('non-finite laser transform')
    x, y, z, qx, qy, qz, qw = (float(v) for v in vals)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if abs(norm - 1.0) > 1e-3:
        raise ValueError('non-unit laser transform quaternion')
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    if abs(roll) > max_tilt_rad or abs(pitch) > max_tilt_rad:
        raise ValueError('laser transform is not planar')
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return {
        'schema': 'motus.scan_mount/1',
        'parent_frame': 'base_link',
        'child_frame': child_frame,
        'status': 'available',
        'reason': None,
        'mount_to_base': {'x': x, 'y': y, 'yaw': yaw, 'source': 'chassis_sdk'},
    }


def reader_resolver(master, resolve):
    # Factory nodes advertise this LAN-only hostname. Limit the alias to this
    # telemetry reader instead of rewriting host-wide DNS or the ROS graph.
    address = urlsplit(master).hostname
    alias = os.environ.get('KUAVO_BATTERY_CHASSIS_HOSTNAME', 'm485-73')
    def lookup(host, *args, **kwargs):
        return resolve(address if host == alias else host, *args, **kwargs)
    return lookup


def reader_socket(master, original):
    # rospy TCPROSTransport calls socket.connect directly, whose C resolver
    # bypasses Python getaddrinfo/gethostbyname overrides.
    address = urlsplit(master).hostname
    alias = os.environ.get('KUAVO_BATTERY_CHASSIS_HOSTNAME', 'm485-73')
    def endpoint(value):
        return (address, *value[1:]) if isinstance(value, tuple) and value[0] == alias else value
    class BatterySocket(original):
        def connect(self, value):
            return super().connect(endpoint(value))
        def connect_ex(self, value):
            return super().connect_ex(endpoint(value))
    return BatterySocket


def collect(master, output, stopping, frames=None):
    import logsafe
    logsafe.install(check_fd=False)
    os.environ['ROS_MASTER_URI'] = master
    socket.getaddrinfo = reader_resolver(master, socket.getaddrinfo)
    socket.gethostbyname = reader_resolver(master, socket.gethostbyname)
    socket.socket = reader_socket(master, socket.socket)
    import genpy.dynamic
    import rospy
    rospy.init_node('motus_kuavo5w_battery_reader', anonymous=True, disable_signals=True)
    lock, latest, classes = threading.RLock(), {}, {}

    def receive(topic, message):
        try:
            header = message._connection_header
            expected_type, expected_md5 = SCHEMAS[topic]
            if (header.get('type'), header.get('md5sum')) != (expected_type, expected_md5):
                raise ValueError('unverified battery wire schema')
            if len(message._buff) > 65536 or len(header.get('message_definition', '')) > 262144:
                raise ValueError('oversized battery message/definition')
            with lock:
                if topic not in classes:
                    cls = genpy.dynamic.generate_dynamic(expected_type, header['message_definition'])[expected_type]
                    if cls._md5sum != expected_md5:
                        raise ValueError('battery definition does not match pinned schema')
                    classes[topic] = cls
                decoded = classes[topic]().deserialize(message._buff)
                values = {name: getattr(decoded, name) for name in FIELDS if hasattr(decoded, name)}
                values = {name: None if isinstance(value, float) and not math.isfinite(value) else value
                          for name, value in values.items()}
                latest[topic] = {'received_ms': int(time.time() * 1000),
                    'message_type': expected_type, 'md5': expected_md5,
                    'values': values}
        except Exception as exc:
            rospy.logwarn_throttle(10, 'battery relay rejected %s: %s', topic, type(exc).__name__)

    subscribers = [rospy.Subscriber(topic, rospy.AnyMsg, lambda msg, t=topic: receive(t, msg), queue_size=1)
                   for topic in SCHEMAS]
    tf_buffer = None
    tf_listener = None
    laser_mount_sent_at = float('-inf')
    if frames is not None:
        types=telemetry_types();previous={}
        def forward(spec,message):
            packet=telemetry_frame(spec,message,time.monotonic(),previous)
            if packet is not None:
                try:frames.put_nowait(packet)
                except queue.Full:pass  # No unbounded image backlog.
        subscribers += [rospy.Subscriber(spec[0],types[spec[2]],lambda m,s=spec:forward(s,m),
                            queue_size=1,tcp_nodelay=True,buff_size=2_000_000) for spec in TELEMETRY]
        try:
            import tf2_ros
            tf_buffer = tf2_ros.Buffer()
            tf_listener = tf2_ros.TransformListener(tf_buffer)
        except Exception:
            tf_buffer = None
    while not stopping.is_set() and not rospy.is_shutdown():
        with lock:
            now = int(time.time() * 1000)
            sources = {topic: value for topic, value in latest.items() if 0 <= now - value['received_ms'] <= 5000}
        try:
            output.put_nowait(sources)
        except queue.Full:
            try:output.get_nowait()
            except queue.Empty:pass
            try:output.put_nowait(sources)
            except queue.Full:pass
        if tf_buffer is not None and frames is not None and time.monotonic() - laser_mount_sent_at >= 2.:
            try:
                tf_msg = tf_buffer.lookup_transform('base_link', 'laser', rospy.Time(0), rospy.Duration(0))
                t = tf_msg.transform
                pkt = laser_mount_packet(
                    t.translation.x, t.translation.y, t.translation.z,
                    t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w,
                )
                frames.put_nowait(('__laser_mount__', time.monotonic(), json.dumps(pkt, allow_nan=False).encode('utf-8')))
                laser_mount_sent_at = time.monotonic()
            except Exception:
                pass
        stopping.wait(1.)
    for subscriber in subscribers:
        subscriber.unregister()
    rospy.signal_shutdown('battery reader stopped')


def main():
    import logsafe
    logsafe.install(check_fd=False)
    # A rospy node has exactly one master. Spawn the reader BEFORE initializing
    # the publisher, and carry only bounded battery JSON across the boundary.
    context = multiprocessing.get_context('spawn')
    output, frames, stopping = context.Queue(2), context.Queue(16), context.Event()
    master = os.environ.get('KUAVO_BATTERY_MASTER', 'http://192.168.26.22:11311')
    reader = context.Process(target=collect, args=(master, output, stopping,frames))
    reader.start()
    import rospy
    from std_msgs.msg import String
    rospy.init_node('motus_kuavo5w_battery_relay', disable_signals=False)
    publisher = rospy.Publisher('/motus/kuavo5w/battery', String, queue_size=1)
    laser_mount_pub = rospy.Publisher('/motus/kuavo5w/laser_mount', String, queue_size=2, latch=True)
    types=telemetry_types()
    specs={s[0]:s for s in TELEMETRY}
    publishers={s[0]:rospy.Publisher(s[1],types[s[2]],queue_size=1) for s in TELEMETRY}
    import rosgraph
    graph=rosgraph.Master(rospy.get_name())
    odom_pub=None
    odom_check_at=float('-inf')
    odom_allowed=False
    sources = {}
    battery_published_at=float('-inf')
    try:
        while not rospy.is_shutdown():
            if not reader.is_alive():
                raise RuntimeError('battery_reader_exited')  # systemd restarts telemetry only.
            try:
                sources = output.get(timeout=.02)
            except queue.Empty:
                pass
            now = int(time.time()*1000)
            if time.monotonic()-odom_check_at >= 1.:
                try:odom_allowed=controller_odom_owner(graph.getSystemState()[0],rospy.get_name())
                except Exception:odom_allowed=False
                odom_check_at=time.monotonic()
                if odom_allowed and odom_pub is None:
                    odom_pub=rospy.Publisher('/odom',types['Odometry'],queue_size=1)
                elif not odom_allowed and odom_pub is not None:
                    odom_pub.unregister();odom_pub=None
            sources = {topic:value for topic,value in sources.items()
                       if 0 <= now-value['received_ms'] <= 5000}
            if time.monotonic()-battery_published_at >= 1.:
                publisher.publish(String(data=json.dumps({'sources':sources},allow_nan=False)))
                battery_published_at=time.monotonic()
            for _ in range(16):
                try:source,received,data=frames.get_nowait()
                except queue.Empty:break
                if source == '__laser_mount__' and 0 <= time.monotonic()-received <= 5. and len(data) <= 4096:
                    laser_mount_pub.publish(String(data=data.decode('utf-8')))
                    continue
                spec=specs.get(source)
                if spec and 0 <= time.monotonic()-received <= .5 and len(data)<=spec[5]:
                    message=types[spec[2]]().deserialize(data)
                    publishers[source].publish(message)
                    if (source=='/odom' and odom_allowed and odom_pub is not None
                            and controller_odom_valid(message,time.time())):
                        odom_pub.publish(message)
    finally:
        stopping.set()
        reader.join(3.)
        if reader.is_alive():reader.terminate();reader.join(2.)
        output.close()
        frames.close()


if __name__ == '__main__':
    main()
