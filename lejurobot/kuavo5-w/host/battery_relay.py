#!/usr/bin/env python3
"""Read known battery wire schemas without installing the chassis SDK.

Use the exact observed type+MD5 pair, bounded TCPROS definitions and frames.
Only publishes a standard String telemetry envelope, never actuator messages.
"""
import json
import math
import threading
import multiprocessing
import queue
import os
import socket
import time
from urllib.parse import urlsplit

SCHEMAS = {
    '/battery': ('leju_mobile_base_msgs/Battery', '194127313f3eab30becb94a79e4c5562'),
    '/jaten_behavior_manager/out/leju/battery': ('jaten_msgs/leju_battery', '29a3d6075735cfbefd0218e8a3a12e0d'),
    '/jaten_behavior_manager/out/leju/small_battery': ('jaten_msgs/leju_battery', '29a3d6075735cfbefd0218e8a3a12e0d'),
}
FIELDS = ('voltage', 'current', 'percentage', 'temperature', 'status', 'time_remaining', 'health', 'battery_door_di')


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


def collect(master, output, stopping):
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
        stopping.wait(1.)
    for subscriber in subscribers:
        subscriber.unregister()
    rospy.signal_shutdown('battery reader stopped')


def main():
    # A rospy node has exactly one master. Spawn the reader BEFORE initializing
    # the publisher, and carry only bounded battery JSON across the boundary.
    context = multiprocessing.get_context('spawn')
    output, stopping = context.Queue(2), context.Event()
    master = os.environ.get('KUAVO_BATTERY_MASTER', 'http://192.168.26.22:11311')
    reader = context.Process(target=collect, args=(master, output, stopping))
    reader.start()
    import rospy
    from std_msgs.msg import String
    rospy.init_node('motus_kuavo5w_battery_relay', disable_signals=False)
    publisher = rospy.Publisher('/motus/kuavo5w/battery', String, queue_size=1)
    sources = {}
    try:
        while not rospy.is_shutdown():
            if not reader.is_alive():
                raise RuntimeError('battery_reader_exited')  # systemd restarts telemetry only.
            try:
                sources = output.get(timeout=1.)
            except queue.Empty:
                pass
            now = int(time.time()*1000)
            sources = {topic:value for topic,value in sources.items()
                       if 0 <= now-value['received_ms'] <= 5000}
            publisher.publish(String(data=json.dumps({'sources':sources},allow_nan=False)))
    finally:
        stopping.set()
        reader.join(3.)
        if reader.is_alive():reader.terminate();reader.join(2.)
        output.close()


if __name__ == '__main__':
    main()
