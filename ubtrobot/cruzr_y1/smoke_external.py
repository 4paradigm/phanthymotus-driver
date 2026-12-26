#!/usr/bin/env python3
"""Opt-in read-only hardware smoke test; never creates motion cards or commands."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='eno1')
    parser.add_argument('--robot-ip', default='192.168.1.4')
    parser.add_argument('--domain', type=int, default=23)
    parser.add_argument('--port', type=int, default=18749,
                        help='Temporary loopback RPC port, distinct from the deployed worker')
    parser.add_argument('--timeout', type=float, default=20)
    parser.add_argument('--check-core', action='store_true',
                        help='Also verify card publication on an isolated local domain 42')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 < args.timeout <= 120:
        parser.error('port must be 1..65535 and timeout must be 0..120 seconds')
    from device import WorkerClient
    from laser_mount import checked_mount
    from reader_process import ReaderProcess
    env = {'CRUZR_Y1_ROBOT_INTERFACE': args.interface,
           'CRUZR_Y1_ROBOT_IP': args.robot_ip, 'CRUZR_Y1_ROBOT_DOMAIN': str(args.domain),
           'CRUZR_Y1_WORKER_URL': f'http://127.0.0.1:{args.port}'}
    os.environ.update(env)
    client = WorkerClient(env['CRUZR_Y1_WORKER_URL'], timeout_s=2)
    try:
        client.health()
    except Exception:
        pass
    else:
        raise RuntimeError('smoke_port_already_in_use')
    with ReaderProcess({}):
        deadline, last_error = time.monotonic() + args.timeout, 'reader_not_ready'
        while time.monotonic() < deadline:
            try:
                health = client.health()
                if health.get('backend') not in ('external_ros_readonly', 'external_ros_factory'):
                    raise RuntimeError('unexpected_worker_backend')
                odom = client.call('chassis.odometry')
                imu = client.call('imu.latest')['measurement']
                scan = client.call('lidar.latest')['scan']
                assert odom.get('pose') and odom.get('twist'), 'odometry_fields_missing'
                assert imu.get('angular_velocity') and imu.get('linear_acceleration'), 'imu_fields_missing'
                assert scan.get('ranges'), 'laser_ranges_missing'
                mount = checked_mount(scan, now=time.monotonic())
                core = check_core(args.timeout) if args.check_core else 'not_requested'
                health = client.health()
                print(json.dumps({'health': health, 'core': core, 'scan_ranges': len(scan['ranges']),
                                  'odom_frame': odom.get('header', {}).get('frame_id'),
                                  'laser_mount_to_base': mount,
                                  'scan_frame': scan.get('frame_id'), 'result': 'PASS'}, ensure_ascii=False))
                return
            except Exception as exc:
                last_error = str(exc)
                time.sleep(0.25)
        raise RuntimeError(f'external_reader_smoke_failed: {last_error}')


def check_core(timeout):
    # Set the parent's loopback transport before creating any parent ROS context.
    local_profile = Path(__file__).with_name('dds-local.xml')
    if not local_profile.is_file():
        local_profile = Path('/opt/phanthy-motus/dds-local.xml')
    os.environ.update(ROS_DOMAIN_ID='42', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(local_profile),
                      FASTDDS_DEFAULT_PROFILES_FILE=str(local_profile))
    from common.vendor_runtime import DualDomainROS2
    from device import build_plugins
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String, UInt8MultiArray
    from sensor_msgs.msg import LaserScan
    namespace = 'cruzr_y1_smoke_' + str(os.getpid())
    ros = DualDomainROS2(42, 42)
    plugins = build_plugins({'plugins': {name: {'enabled': True, 'hz': 10}
                                          for name in ('imu', 'laser_scan', 'loco_state')}},
                            namespace, ros)
    counts = {'imu': 0, 'laser_scan': 0, 'loco_state': 0, 'loco_display': 0, 'laser_points': 0, 'laser_json': 0}
    node = Node(namespace + '_observer', context=ros.ctx_core)
    subscriptions = []
    def received(name, message):
        if name == 'laser_points':
            import struct
            step, count = struct.unpack_from('<II', bytes(message.data))
            if step != 16 or count == 0 or len(message.data) != 8 + step * count:
                raise ValueError('pointcloud_preview_envelope_invalid')
        elif name != 'laser_scan':
            json.loads(message.data)  # Require actual JSON, not just a message.
        counts[name] += 1
    for name, kind, suffix in (('imu', String, 'state/imu'),
                                ('loco_state', String, 'state/odom'),
                                ('laser_scan', LaserScan, 'scan'),
                                ('loco_display', String, 'loco/state'),
                                ('laser_points', UInt8MultiArray, 'state/laser_scan/points'),
                                ('laser_json', String, 'state/laser_scan')):
        subscriptions.append(node.create_subscription(kind, '/' + namespace + '/' + suffix,
                              lambda msg, name=name: received(name, msg),
                              qos_profile_sensor_data))
    ros.executor_core.add_node(node)
    ros.start_spin()
    try:
        for plugin in plugins:
            plugin.start()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if all(counts.values()):
                return {'domain_id': 42, 'received': counts.copy()}
            time.sleep(0.1)
        raise RuntimeError('core_publication_timeout: ' + repr(counts))
    finally:
        for plugin in reversed(plugins):
            plugin.stop()
        ros.executor_core.remove_node(node)
        node.destroy_node()
        ros.shutdown()


if __name__ == '__main__':
    main()
