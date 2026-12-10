"""Dual-source Q1 joint telemetry: iceoryx and ROS 2, whichever is live.

Official high-level mode publishes joint/IMU on iceoryx; low-level development
mode publishes the same data on ROS 2. Listening to both and forwarding the
freshest sample makes a mode switch transparent, without restarting the card.

Read-only: nothing here publishes to the robot.
"""
import os
import selectors
from pathlib import Path
import struct
import subprocess
import time

STALE_SOURCE = 2.0
STAMP_STALE_AFTER = 1.5
STAMP_MAX_FUTURE = 5.0
LOOP = 0.05
READER = "/work/primebot/q1/iox_reader"


def _packet(raw):
    if len(raw) < 6 or struct.unpack_from("<I", raw)[0] != len(raw):
        raise ValueError("Invalid AimRT packet length")
    pos = 4
    length = raw[pos]
    pos += 1
    encoding = raw[pos:pos + length].decode("ascii")
    pos += length
    if pos >= len(raw):
        raise ValueError("Missing AimRT context")
    count = raw[pos]
    pos += 1
    for _ in range(count * 2):
        length = struct.unpack_from("<H", raw, pos)[0]
        pos += 2 + length
        if pos > len(raw):
            raise ValueError("Invalid AimRT context length")
    if encoding != "ros2" or pos >= len(raw):
        raise ValueError("Unsupported serialization: " + encoding)
    return raw[pos:]


def stamp_fresh(data, now_wall):
    """True when the vendor header stamp is valid and recent."""
    if not isinstance(data, dict) or not data.get("stamp_valid", False):
        return False
    stamp = data.get("stamp") or {}
    age = now_wall - (stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9)
    return -STAMP_MAX_FUTURE <= age <= STAMP_STALE_AFTER


def select_source(latest, now, now_wall, stale=STALE_SOURCE):
    """Freshest source whose receive time AND vendor stamp are fresh."""
    fresh = []
    for name, (received, data) in latest.items():
        if not 0 <= now - received <= stale:
            continue
        if not stamp_fresh(data, now_wall):
            continue
        fresh.append((received, name))
    if not fresh:
        return None
    return max(fresh)[1]


def newest_attitude(samples, now, max_age=0.5):
    """Pick the freshest attitude sample, ignoring stale ones."""
    newest = None
    for received, quat in samples.values():
        if newest is None or received > newest[0]:
            newest = (received, quat)
    if newest is None or now - newest[0] > max_age:
        return None
    return newest


def reader_due(present, retry_at, now):
    """Whether a missing iceoryx reader should be started now."""
    return (not present) and now >= retry_at


def configure_robot_dds():
    from ament_index_python.packages import get_package_share_directory
    profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[key] = os.environ.get("Q1_FASTDDS_PROFILE", str(profile))


def read_dual(domain, output, stopping, expected):
    from common import logsafe
    logsafe.install(check_fd=False)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from aimdk_msgs.msg import JointStateArray
    from sensor_msgs.msg import Imu
    from joints import decode_joints, decode_orientation

    forced = os.environ.get("Q1_JOINT_TRANSPORT", "auto")
    if forced not in ("auto", "iceoryx", "ros2"):
        raise ValueError("Q1_JOINT_TRANSPORT must be auto, iceoryx or ros2")
    use_iox = forced in ("auto", "iceoryx")
    use_ros = forced in ("auto", "ros2")

    configure_robot_dds()
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("primebot_q1_dual_reader", start_parameter_services=False)

    joints, attitude = {}, {}
    errors = {}

    def ros_joints(msg):
        now = time.monotonic()
        try:
            joints["ros2"] = (now, decode_joints(msg, expected))
        except ValueError as exc:
            errors["ros2"] = (now, str(exc))

    def ros_imu(msg):
        attitude["ros2"] = (time.monotonic(), decode_orientation(msg))

    if use_ros:
        node.create_subscription(JointStateArray, os.environ.get("Q1_JOINT_TOPIC", "/aima/hal/joint/state"), ros_joints,
                                 qos_profile_sensor_data)
        node.create_subscription(Imu, os.environ.get("Q1_IMU_TOPIC", "/aima/hal/imu/state"), ros_imu, qos_profile_sensor_data)

    reader = None
    pipe = None
    selector = None
    buffer = bytearray()
    next_reader_start = 0.0

    def start_reader():
        nonlocal reader, pipe, selector, next_reader_start
        try:
            reader = subprocess.Popen([READER], stdout=subprocess.PIPE)
            pipe = reader.stdout
            selector = selectors.DefaultSelector()
            selector.register(pipe, selectors.EVENT_READ)
        except OSError:
            reader = pipe = selector = None
            next_reader_start = time.monotonic() + 30
        else:
            buffer.clear()
            next_reader_start = 0.0

    if use_iox:
        start_reader()

    def read_iceoryx():
        if not selector or not selector.select(0):
            return
        chunk = os.read(pipe.fileno(), 65536)
        if not chunk:
            raise RuntimeError("iceoryx stream closed")
        buffer.extend(chunk)
        while True:
            pos = buffer.find(b"PYQ1")
            if pos < 0:
                del buffer[:-3]
                return
            if pos:
                del buffer[:pos]
            if len(buffer) < 9:
                return
            kind, length = struct.unpack_from("<BI", buffer, 4)
            if kind not in (0, 1) or not 6 <= length <= 65536:
                raise ValueError("Invalid telemetry frame")
            if len(buffer) < 9 + length:
                return
            raw = _packet(bytes(buffer[9:9 + length]))
            del buffer[:9 + length]
            now = time.monotonic()
            if kind == 1:
                attitude["iceoryx"] = (now, decode_orientation(deserialize_message(raw, Imu)))
            else:
                joints["iceoryx"] = (now, decode_joints(deserialize_message(raw, JointStateArray), expected))

    last_forwarded = 0.0
    try:
        while not stopping.is_set():
            if use_iox and reader is not None and reader.poll() is not None:
                if selector:
                    selector.close()
                if pipe:
                    pipe.close()
                reader = pipe = selector = None
                next_reader_start = time.monotonic() + 30
            if use_iox and reader_due(reader is not None, next_reader_start, time.monotonic()):
                start_reader()
            if use_iox and reader is not None:
                try:
                    read_iceoryx()
                except (ValueError, RuntimeError, OSError, struct.error) as exc:
                    errors["iceoryx"] = (time.monotonic(), str(exc))
                    if selector:
                        selector.close()
                    if pipe:
                        pipe.close()
                    reader.terminate()
                    reader = pipe = selector = None
                    next_reader_start = time.monotonic() + 30
            if use_ros:
                rclpy.spin_once(node, timeout_sec=LOOP)

            now = time.monotonic()
            now_wall = time.time()
            source = select_source(joints, now, now_wall)
            if source is None:
                for name, (received, data) in joints.items():
                    if 0 <= now - received <= STALE_SOURCE and not stamp_fresh(data, now_wall):
                        errors[name] = (now, "stale source stamp")
            if source is not None:
                received, data = joints[source]
                if received > last_forwarded:
                    last_forwarded = received
                    newest = newest_attitude(attitude, now)
                    payload = dict(data)
                    payload["_attitude"] = (
                        {"received": newest[0], "quat": newest[1]}
                        if newest else None)
                    payload["transport"] = source
                    output.send((received, payload, None))
            else:
                for name, (when, message) in list(errors.items()):
                    if now - when <= .5:
                        output.send((now, None, f"{name}: {message}"))
                        errors.pop(name, None)
                time.sleep(LOOP)
    finally:
        if selector:
            selector.close()
        if reader is not None:
            reader.terminate()
            try:
                reader.wait(timeout=2)
            except subprocess.TimeoutExpired:
                reader.kill()
                reader.wait()
            if pipe:
                pipe.close()
        node.destroy_node()
        rclpy.try_shutdown()
        output.close()
