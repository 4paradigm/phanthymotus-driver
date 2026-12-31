"""Read-only robot DDS reader. Runs in a separate process from domain 42."""
from __future__ import annotations

import ipaddress
from array import array
from collections import deque
from contextlib import ExitStack
import math
import os
import socket
import struct
import threading
import time
from pathlib import Path
from xml.sax.saxutils import escape
from laser_mount import LaserMount, scan_deadline
from telemetry import MS, ODOM_AGE_MS, OdomClock, header_stamp_ns, planar_yaw, source_timing


_STALL_S = 5.
_RETRY_S = 30.


def network_settings(environ=None, address_lookup=None):
    env = os.environ if environ is None else environ
    interface = env.get('CRUZR_Y1_ROBOT_INTERFACE', 'eno1')
    if not interface or len(interface.encode()) > 15 or not interface.replace('_', '').replace('-', '').replace('.', '').isalnum():
        raise ValueError('invalid_robot_interface')
    if address_lookup is None:
        def address_lookup(name):
            import fcntl
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                return socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915,
                    struct.pack('256s', name.encode()))[20:24])
    local = ipaddress.IPv4Address(address_lookup(interface))
    peer = ipaddress.IPv4Address(env.get('CRUZR_Y1_ROBOT_IP', '192.168.1.4'))
    network = ipaddress.IPv4Network(f'{peer}/24', strict=False)
    if (local not in network or local == peer or local in (network.network_address, network.broadcast_address)
            or local.is_loopback or peer.is_loopback or peer.is_multicast):
        raise ValueError('robot_interface_requires_distinct_same_subnet_ipv4')
    domain = int(env.get('CRUZR_Y1_ROBOT_DOMAIN', '23'))
    if not 0 <= domain <= 232 or domain == 42:
        raise ValueError('robot_domain_must_be_valid_and_isolated_from_42')
    return str(local), str(peer), domain


def dds_profile(local, peer):
    local, peer = escape(str(ipaddress.IPv4Address(local))), escape(str(ipaddress.IPv4Address(peer)))
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor><transport_id>robot_wired</transport_id>
    <type>UDPv4</type><interfaceWhiteList><address>{local}</address></interfaceWhiteList>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="cruzr_external" is_default_profile="true"><rtps>
    <userTransports><transport_id>robot_wired</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports><builtin>
      <metatrafficUnicastLocatorList><locator><udpv4><address>{local}</address></udpv4></locator></metatrafficUnicastLocatorList>
      <initialPeersList><locator><udpv4><address>{peer}</address></udpv4></locator></initialPeersList>
    </builtin>
    <defaultUnicastLocatorList><locator><udpv4><address>{local}</address></udpv4></locator></defaultUnicastLocatorList>
  </rtps></participant>
</profiles>'''


def message_dict(value):
    """ROS messages and array.array -> JSON values, without importing ROS here."""
    if hasattr(value, 'get_fields_and_field_types'):
        return {name: message_dict(getattr(value, name)) for name in value.get_fields_and_field_types()}
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {name: message_dict(item) for name, item in value.items()}
    if isinstance(value, array) and value.typecode in ('f', 'd'):
        # LaserScan ranges and intensities contain only floats. Preserve beam
        # positions, including missing returns, without redispatching each one.
        return [item if math.isfinite(item) else None for item in value]
    return [message_dict(item) for item in value]


def _wheel_pose(data):
    header = data.get('header') or {}
    if header.get('frame_id') != 'odom' or data.get('child_frame_id') != 'base_link':
        return None
    pose = (data.get('pose') or {}).get('pose') or {}
    p = pose.get('position') or {}
    x, y, yaw = p.get('x'), p.get('y'), planar_yaw(pose.get('orientation'))
    if yaw is None or not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y)):
        return None
    return [x, y, yaw]


def _scan_pose(history, received, stamp):
    """Use only wheel samples already present when this scan is first read.

    Both source and host receipt must be close. The factory source clocks
    are unverified, so this pose is for diagnostics only, never a cloud TF.
    """
    if stamp is None:
        return None, None
    before = after = None
    for source, receipt, pose in history:
        if abs(received - receipt) > .1 or abs(stamp - source) > 100_000_000:
            continue
        if source <= stamp:
            before = source, pose
        else:
            after = source, pose
            break
    if before is None:
        return None, None
    t0, p0 = before
    lag = (stamp - t0) / 1e6
    if t0 == stamp or after is None:
        return p0, dict(method='exact' if t0 == stamp else 'previous', before_ms=lag)
    t1, p1 = after
    u = (stamp - t0) / (t1 - t0)
    xy = [a + u*(b-a) for a, b in zip(p0[:2], p1[:2])]
    yaw = p0[2] + u * math.remainder(p1[2] - p0[2], math.tau)
    return [*xy, math.remainder(yaw, math.tau)], dict(
        method='interpolated', before_ms=lag, after_ms=(t1-stamp)/1e6)


class SnapshotBackend:
    REQUIRED = ("odom", "imu", "scan")
    METHODS = {'chassis.odometry': 'odom', 'imu.latest': 'imu', 'lidar.latest': 'scan', 'mapping.grid': 'map'}

    def __init__(self, max_age_s=1.0, clock=time.monotonic):
        self.max_age_s = float(max_age_s)
        if not math.isfinite(self.max_age_s) or self.max_age_s <= 0:
            raise ValueError('max_age_s_must_be_positive')
        self.clock, self.lock, self.samples, self.sequence = clock, threading.Lock(), {}, 0
        self.source_stamps = {}
        self._restart_stamps = {}
        self.laser_mount = LaserMount()
        self._wheel_poses = deque(maxlen=32)
        self._odom_clock = OdomClock()

    def reset_subscriptions(self, source=None):
        # Called only after detaching the old subscriptions, on the spin thread.
        # Preserve the RPC sequence: cards use it to suppress duplicate frames.
        with self.lock:
            if source is None:
                # A board reboot may also reset its clock and TF history.
                self.laser_mount = LaserMount()
                self._restart_stamps = dict.fromkeys(self.source_stamps)
                for key in (*self.REQUIRED, 'pose'):
                    self.samples.pop(key, None)
            else:
                self.samples.pop(source, None)
                if source in self._restart_stamps:
                    self._restart_stamps[source] = None
            if source is None or source == 'odom':
                self._wheel_poses.clear()
                self._odom_clock = OdomClock()

    def _new_clock_epoch(self, source, stamp, received):
        """After a full rebind, require a progressing stream before accepting a clock reset."""
        if source not in self._restart_stamps:
            return False
        if self.source_stamps[source] - stamp <= _STALL_S * 1e9:
            self._restart_stamps[source] = None
            return False
        candidate = self._restart_stamps[source]
        if candidate:
            first, first_stamp, prior, last_rx, count = candidate
            elapsed = received - last_rx
            delta = (stamp - prior) / 1e9
            if (0 < delta <= self.max_age_s and 0 < elapsed <= self.max_age_s
                    and abs((stamp - first_stamp) / 1e9 - (received - first)) < .05):
                if count >= 2 and received - first >= .1:
                    return True
                self._restart_stamps[source] = (first, first_stamp, stamp, received, count + 1)
                return False
        self._restart_stamps[source] = (received, stamp, stamp, received, 1)
        return False

    def receive_laser_tf(self, message, topic):
        # Ignore map, odometry and joint transforms before converting ROS fields.
        for tf in message.transforms:
            if tf.child_frame_id == 'laser':
                with self.lock:
                    self.laser_mount.update(message_dict(tf), topic, self.clock())

    def receive(self, source, message):
        # Timestamp once on entry to the robot-domain reader. A later
        # RPC, polling cycle or subscription callback must not renew this age.
        received, receipt_ns = self.clock(), time.time_ns()
        if source == 'map':
            width, height = message.info.width, message.info.height
            if width*height > 4_000_000 or width*height != len(message.data):
                return
            data = {'width':width, 'height':height, 'resolution':message.info.resolution,
                    'origin':message_dict(message.info.origin), 'header':message_dict(message.header),
                    'data_bytes':array('b',message.data).tobytes()}
        else:
            data = message_dict(message)
        stamp = header_stamp_ns(data.get('header'))
        with self.lock:
            if source == 'odom' and stamp and source in self.samples:
                last_rx, _, previous = self.samples[source]
                last_stamp = previous['timing'].get('source_stamp_ns')
                if last_stamp and stamp - last_stamp > (received - last_rx) * 1e9 + ODOM_AGE_MS * MS:
                    # One corrupt future stamp must not suppress every subsequent
                    # good frame. Sustained jumps require a subscription rebind.
                    return
            if (source != 'map' and stamp is not None and stamp <= self.source_stamps.get(source, -1)
                    and not self._new_clock_epoch(source, stamp, received)):
                return
            if stamp is not None:
                self.source_stamps[source] = stamp
            self._restart_stamps.pop(source, None)
            data['timing'] = source_timing(data, receipt_ns, receipt_monotonic_s=received)
            if source == 'odom':
                self._odom_clock.observe(data['timing'], (
                    (key, self.samples[key][2]['timing']) for key in ('pose', 'scan')
                    if key in self.samples))
                pose = _wheel_pose(data)
                if stamp is None or pose is None:
                    self._wheel_poses.clear()
                else:
                    self._wheel_poses.append((stamp, received, pose))
            if source == 'scan':
                # Bind geometry to this capture. Later TF updates cannot relabel
                # a cached scan or turn it into another observation.
                data.update(self.laser_mount.for_scan(data.get('header') or {}, received, self.max_age_s))
                # Navi's frame-less point-cloud input starts its 600 ms age
                # window on receipt. Never inject an already expired sample.
                data['scan_deadline'] = scan_deadline(received, self.max_age_s)
            self.sequence += 1
            self.samples[source] = (received, self.sequence, data)

    def health(self):
        with self.lock:
            ages = {name: max(0, self.clock() - item[0]) for name, item in self.samples.items()}
        return {'state': 'ready' if all(name in ages and ages[name] <= self.max_age_s
                                      for name in self.REQUIRED) else 'loading',
                'backend': 'external_ros_readonly', 'control_available': False,
                'sources_age_s': ages, 'max_age_s': self.max_age_s,
                'capabilities': list(self.METHODS)}

    async def dispatch(self, method, params):
        # These calls control only the local subscription consumer, never the robot.
        if method in ('lidar.start', 'lidar.stop'):
            return {'state': 'running' if method.endswith('start') else 'idle', 'read_only': True}
        source = self.METHODS.get(method)
        if source is None:
            raise RuntimeError('unsupported_snapshot_method: '+method)
        with self.lock:
            sample = self.samples.get(source)
            if source == 'scan' and sample is not None:
                received, _, data = sample
                if 'diagnostic_pose' not in data:
                    # Freeze the pair on first read without waiting for another sample.
                    data['diagnostic_pose'], data['odom_pair'] = _scan_pose(
                        self._wheel_poses, received, data['timing'].get('source_stamp_ns'))
        if sample is None:
            return {'source_state': 'unavailable' if source == 'map' else 'loading', 'source': source}
        received, sequence, data = sample
        if source == 'map':
            # Occupancy maps are often static/latched: age is diagnostic, not
            # the one-second dynamic-sensor freshness rule. Selection verifies
            # map identity/geometry and requires new pixels after map changes.
            return {**data, 'source_state':'running', 'sequence':sequence,
                    'receive_age_s':self.clock()-received}
        if self.clock() - received > self.max_age_s:
            return {'source_state': 'stale', 'source': source, 'age_s': self.clock() - received}
        if source == 'odom':
            with self.lock:
                pose_sample = self.samples.get('pose')
            localization = {'source_state': 'loading'}
            if pose_sample is not None:
                age = self.clock() - pose_sample[0]
                localization = ({**pose_sample[2], 'source_state': 'running', 'age_s': age}
                                if age <= self.max_age_s else {'source_state': 'stale', 'age_s': age})
            # Receipt sequence works even for firmware which publishes a zero stamp.
            return {**data, 'timestamp': sequence, 'source_header': data.get('header'),
                    'source': 'ros-adapter', 'localization': localization}
        if source == 'imu':
            return {'measurement': data, 'timestamp': sequence, 'timing': data['timing']}
        return {'sequence': sequence,
                'scan': {**data, 'frame_id': data.get('header', {}).get('frame_id', '')}}


def _available_network():
    try:
        settings = network_settings()
        # DHCP may leave an address assigned for several seconds after link loss.
        interface = os.environ.get('CRUZR_Y1_ROBOT_INTERFACE', 'eno1')
        carrier = Path('/sys/class/net') / interface / 'carrier'
        if carrier.exists() and carrier.read_text().strip() != '1':
            return None
        return settings
    except (OSError, ValueError):
        return None


def _spin_subscriptions(node, snapshots, bound, discovery_s):
    """Return a new network binding for a DDS rebuild, or None on ROS shutdown."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import Odometry, OccupancyGrid
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu, LaserScan
    # Both inputs feed latest-only consumers. Do not drain old scans after
    # a busy callback and present them as newly received observations.
    latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    topics = {
        'odom': (Odometry, '/odom', latest),
        'imu': (Imu, '/imu', qos_profile_sensor_data),
        'scan': (LaserScan, '/scan', latest),
        'pose': (PoseStamped, '/slam/pose', qos_profile_sensor_data),
    }

    def subscribe(source):
        message_type, topic, qos = topics[source]
        return node.create_subscription(message_type, topic,
            lambda msg: snapshots.receive(source, msg), qos)

    dynamic = {source: subscribe(source) for source in topics}
    node.create_subscription(OccupancyGrid, '/map',
        lambda msg: snapshots.receive('map', msg), QoSProfile(depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        from tf2_msgs.msg import TFMessage
    except ImportError:
        # Raw scans and the rest of the reader remain available.
        snapshots.laser_mount.error = 'lidar_tf2_msgs_unavailable'
    else:
        node.create_subscription(TFMessage, '/tf_static',
            lambda msg: snapshots.receive_laser_tf(msg, '/tf_static'), QoSProfile(depth=8,
                reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(TFMessage, '/tf',
            lambda msg: snapshots.receive_laser_tf(msg, '/tf'), qos_profile_sensor_data)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        started = snapshots.clock()
        check_at = started + 1.
        timeout = max(_STALL_S, snapshots.max_age_s * 2)
        retry_at = {}
        while rclpy.ok():
            executor.spin_once(timeout_sec=.5)
            now = snapshots.clock()
            if now < check_at:
                continue
            check_at = now + 1.
            ages = snapshots.health()['sources_age_s']
            stale = []
            for source in snapshots.REQUIRED:
                if source in ages:
                    retry_at.pop(source, None)
                    if ages[source] >= timeout:
                        stale.append(source)
                elif now - started >= max(timeout, discovery_s):
                    stale.append(source)
            if not stale:
                continue
            current = _available_network()
            if current is None:
                continue
            if current != bound or len(stale) == len(snapshots.REQUIRED):
                return current

            # Do not repeatedly disconnect healthy sources for one missing sensor.
            for source in stale:
                if now < retry_at.get(source, 0.):
                    continue
                print(f'[external-ros] rebuild stalled subscription /{source}', flush=True)
                if not node.destroy_subscription(dynamic[source]):
                    return current
                snapshots.reset_subscriptions(source)
                dynamic[source] = subscribe(source)
                retry_at[source] = now + _RETRY_S
        # rclpy.ok() became false. Link loss alone keeps the loop waiting above.
        return None
    finally:
        executor.shutdown()


def _run_reader(snapshots, settings, profile):
    discovery_s = _STALL_S
    while True:
        local, peer, domain = settings
        profile.write_text(dds_profile(local, peer))
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        import rclpy
        from rclpy.executors import ExternalShutdownException
        try:
            with ExitStack() as cleanup:
                cleanup.callback(rclpy.try_shutdown)
                rclpy.init()
                node = rclpy.create_node('cruzr_y1_external_reader')
                cleanup.callback(node.destroy_node)
                current = _spin_subscriptions(node, snapshots, settings, discovery_s)
        except (KeyboardInterrupt, ExternalShutdownException):
            return
        except (OSError, RuntimeError) as error:
            # DHCP and link state can change again during participant creation.
            # Keep the shared RPC endpoint alive while awaiting a valid binding.
            print(f'[external-ros] DDS unavailable ({type(error).__name__}), retrying', flush=True)
            current = None
            while current is None:
                time.sleep(_STALL_S)
                current = _available_network()
        if current is None:
            return
        # A new context recreates DDS discovery and the wired UDP transport.
        # The loopback server, camera readers and native sessions stay alive.
        print(f'[external-ros] stalled sources, rebuild DDS on {current[0]}', flush=True)
        # Allow longer discovery after repeated empty generations.
        seen = any(key in snapshots.samples for key in snapshots.REQUIRED)
        discovery_s = _STALL_S if seen else min(_RETRY_S, 2 * discovery_s)
        snapshots.reset_subscriptions()
        settings = current


def main():
    from common import logsafe
    logsafe.install()
    # Set the transport before importing rclpy. This process never joins core DDS.
    settings = network_settings()
    local, peer, domain = settings
    import tempfile
    with tempfile.TemporaryDirectory(prefix='cruzr-dds-') as directory:
        profile = Path(directory) / 'robot.xml'
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(profile)
        os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = str(profile)
        os.environ.pop('ROS_LOCALHOST_ONLY', None)
        os.environ.pop('FASTDDS_BUILTIN_TRANSPORTS', None)
        from rpc import AsyncRunner, make_handler
        from http.server import ThreadingHTTPServer
        snapshots = SnapshotBackend(float(os.environ.get('CRUZR_Y1_SOURCE_MAX_AGE_S', '1.0')))
        from native_backend import NativeBackend
        backend = NativeBackend(snapshots)
        port = int(os.environ.get('CRUZR_Y1_WORKER_PORT', '18748'))
        runner = AsyncRunner()
        server = ThreadingHTTPServer(('127.0.0.1', port), make_handler(backend, runner))
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f'[external-ros] {local} -> {peer} domain={domain}; factory RPC 127.0.0.1:{port}', flush=True)
        try:
            _run_reader(snapshots, settings, profile)
        finally:
            server.shutdown()
            server.server_close()
            runner.close()
            if hasattr(backend, 'close'):
                backend.close()


if __name__ == '__main__':
    main()
