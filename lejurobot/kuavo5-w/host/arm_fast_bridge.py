#!/usr/bin/env python3
"""Loopback binary UDP fast bridge for Kuavo 5-W high-rate arm servoing.

Bypasses single-threaded Python Tornado rosbridge_websocket JSON serialization
on the 50-100+ Hz control loop:
  - Driver -> Host (UDP 127.0.0.1:15751): 244-byte binary packet -> ROS 1 /kuavo_arm_traj
  - Host -> Driver (UDP 127.0.0.1:15752): 340-byte binary packet <- ROS 1 /sensors_data_raw

Loopback-only (127.0.0.1). Validates magic, version, length, and finiteness
before publishing to ROS 1.
"""
from __future__ import annotations

import math
import os
import socket
import struct
import threading
import time

CMD_MAGIC = b'KARM'
SEN_MAGIC = b'KSEN'
PROTOCOL_VERSION = 1
FLAG_HAS_VELOCITY = 1
ARM_DOF = 14
SENSOR_DOF = 20

# <4s H H I Q 14d 14d = 4 + 2 + 2 + 4 + 8 + 112 + 112 = 244 bytes
CMD_STRUCT = struct.Struct('<4sHHIQ14d14d')
# <4s H H Q 20d 20d = 4 + 2 + 2 + 8 + 160 + 160 = 336 bytes
SEN_STRUCT = struct.Struct('<4sHHQ20d20d')

DEFAULT_CMD_PORT = int(os.environ.get('KUAVO_ARM_FAST_CMD_PORT', '15751'))
DEFAULT_SEN_PORT = int(os.environ.get('KUAVO_ARM_FAST_SEN_PORT', '15752'))
DEFAULT_SENSOR_HZ = float(os.environ.get('KUAVO_ARM_FAST_SENSOR_HZ', '100.0'))
ARM_JOINT_NAMES = [f'joint{i}' for i in range(1, ARM_DOF + 1)]


def decode_cmd_packet(data: bytes):
    """Decode and validate a 244-byte KARM UDP packet. Returns (seq, stamp_ns, pos_deg, vel_deg_s_or_none)."""
    if len(data) != CMD_STRUCT.size:
        raise ValueError(f'invalid KARM packet size: {len(data)}')
    fields = CMD_STRUCT.unpack(data)
    magic, version, flags, seq, stamp_ns = fields[:5]
    if magic != CMD_MAGIC or version != PROTOCOL_VERSION:
        raise ValueError('invalid KARM header')
    pos = fields[5:5 + ARM_DOF]
    vel = fields[5 + ARM_DOF:5 + 2 * ARM_DOF]
    if not all(math.isfinite(v) for v in pos):
        raise ValueError('non-finite position in KARM packet')
    if flags & FLAG_HAS_VELOCITY:
        if not all(math.isfinite(v) for v in vel):
            raise ValueError('non-finite velocity in KARM packet')
        return seq, stamp_ns, list(pos), list(vel)
    return seq, stamp_ns, list(pos), None


def encode_sensor_packet(stamp_ns: int, joint_q, joint_v) -> bytes:
    """Encode 20-DoF joint_q and joint_v into a 336-byte KSEN UDP packet."""
    q = [float(v) for v in joint_q[:SENSOR_DOF]]
    v = [float(v) for v in joint_v[:SENSOR_DOF]] if len(joint_v) >= SENSOR_DOF else [0.0] * SENSOR_DOF
    if len(q) != SENSOR_DOF or not all(math.isfinite(x) for x in q) or not all(math.isfinite(x) for x in v):
        raise ValueError('invalid sensor joint vector')
    return SEN_STRUCT.pack(SEN_MAGIC, PROTOCOL_VERSION, SENSOR_DOF, int(stamp_ns), *q, *v)


def main():
    import genpy.dynamic
    import rospy
    from sensor_msgs.msg import JointState

    rospy.init_node('motus_kuavo5w_arm_fast_bridge', anonymous=False)
    cmd_port = DEFAULT_CMD_PORT
    sen_port = DEFAULT_SEN_PORT
    min_sen_dt = 1.0 / max(1.0, DEFAULT_SENSOR_HZ)

    traj_pub = rospy.Publisher('/kuavo_arm_traj', JointState, queue_size=1, tcp_nodelay=True)

    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    cmd_sock.bind(('127.0.0.1', cmd_port))
    cmd_sock.settimeout(0.2)

    sen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sen_target = ('127.0.0.1', sen_port)
    last_sen_mono = [0.0]
    sensor_cls = [None]

    def on_sensors(raw_msg):
        now = time.monotonic()
        if now - last_sen_mono[0] < min_sen_dt:
            return
        try:
            cls = sensor_cls[0]
            if cls is None:
                header = raw_msg._connection_header
                msg_type = header.get('type', 'kuavo_msgs/sensorsData')
                msg_def = header.get('message_definition', '')
                if not msg_def or len(msg_def) > 262144:
                    return
                cls = genpy.dynamic.generate_dynamic(msg_type, msg_def)[msg_type]
                sensor_cls[0] = cls
            msg = cls().deserialize(raw_msg._buff)
            q = msg.joint_data.joint_q
            v = msg.joint_data.joint_v
            if len(q) < SENSOR_DOF:
                return
            last_sen_mono[0] = now
            stamp_ns = msg.header.stamp.to_nsec() if msg.header.stamp.to_nsec() > 0 else time.time_ns()
            pkt = encode_sensor_packet(stamp_ns, q, v)
            sen_sock.sendto(pkt, sen_target)
        except Exception as exc:
            rospy.logwarn_throttle(10.0, 'arm_fast_bridge sensor decode failed: %s', type(exc).__name__)

    use_shm = bool(rospy.get_param('/use_shm_communication', False))
    sen_topic = '/sensors_data_raw_shm' if use_shm else '/sensors_data_raw'
    sub = rospy.Subscriber(sen_topic, rospy.AnyMsg, on_sensors, queue_size=1, tcp_nodelay=True)

    stop_ev = threading.Event()
    rospy.loginfo(
        'motus_kuavo5w_arm_fast_bridge listening udp://127.0.0.1:%d -> /kuavo_arm_traj, %s -> udp://127.0.0.1:%d (%.0f Hz)',
        cmd_port, sen_topic, sen_port, 1.0 / min_sen_dt,
    )

    try:
        while not rospy.is_shutdown() and not stop_ev.is_set():
            try:
                data, _addr = cmd_sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                _seq, _stamp_ns, pos_deg, vel_deg_s = decode_cmd_packet(data)
            except ValueError as exc:
                rospy.logwarn_throttle(5.0, 'arm_fast_bridge rejected packet: %s', exc)
                continue
            js = JointState()
            js.name = ARM_JOINT_NAMES
            js.position = pos_deg
            js.velocity = vel_deg_s if vel_deg_s is not None else []
            js.effort = []
            traj_pub.publish(js)
    finally:
        sub.unregister()
        cmd_sock.close()
        sen_sock.close()


if __name__ == '__main__':
    main()
