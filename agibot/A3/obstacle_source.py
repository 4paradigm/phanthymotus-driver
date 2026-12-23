"""Short-lived ROS subscriptions on the A3 robot context. Never publish commands."""

from pathlib import Path
import time

import numpy as np
import yaml

from agibot.A3.obstacle_monitor import CAMERAS, project, standing_frame
from agibot.A3.spatial_cloud import MapCloudProjector

SENSORS = {
    "415": "waist_front_d415_camera",
    "457": "chest_front_d457_camera",
    "lidar": "neck_middle_livox_lidar",
}
JOINTS = ("arm", "leg", "waist", "neck")
PARAM = Path("/agibot/data/param")


def matrix(q, translation):
    q = np.asarray(q, float)
    if not 0.98 < np.linalg.norm(q) < 1.02 or not np.isfinite(translation).all():
        raise ValueError("invalid_transform")
    x, y, z, w = q / np.linalg.norm(q)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    h = np.eye(4)
    h[:3, :3] += 2 * (w * skew + skew @ skew)
    h[:3, 3] = translation
    return h


def quat(q):
    return [q.x, q.y, q.z, q.w]


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def synchronized(stamps, now):
    return now - 0.45 <= min(stamps) <= max(stamps) <= now and max(stamps) - min(stamps) <= 0.15


def transforms(tf, mounts):
    stamps = []

    def chain(frame):
        h = np.eye(4)
        visited = set()
        while frame != "pelvis_link":
            if frame in visited:
                raise ValueError("tf_cycle")
            visited.add(frame)
            msg = tf[frame]
            stamps.append(stamp(msg))
            t = msg.transform
            p = t.translation
            h = matrix(quat(t.rotation), [p.x, p.y, p.z]) @ h
            frame = msg.header.frame_id
        return h

    poses = {}
    for key, name in SENSORS.items():
        m = mounts[name]
        poses[key] = chain(m["ref_frame"]) @ matrix(
            [m["q"]["q_" + i] for i in "xyzw"], [m["t"]["t_" + i] for i in "xyz"]
        )
    ankles = [chain(side + "_ankle_roll_Link")[:3, 3] for side in ("left", "right")]
    return poses, np.mean(ankles, axis=0), stamps


def fit_floor(points):
    x, y, z = points.T
    valid = (np.hypot(x, y) < 3.5) & (abs(z + 1.077) < 0.055)
    design = np.column_stack((x, y, np.ones_like(x)))
    keep = valid
    for _ in range(3):
        if keep.sum() < 60 or np.linalg.matrix_rank(design[keep]) < 3:
            raise ValueError("insufficient_floor")
        plane = np.linalg.lstsq(design[keep], z[keep], rcond=None)[0]
        keep = valid & (abs(design @ plane - z) < 0.025)
    if keep.sum() < 60 or np.linalg.norm(plane[:2]) > 0.04 or abs(plane[2] + 1.077) > 0.03:
        raise ValueError("uncertain_floor")
    return plane


def verify_pose(messages, model):
    joints = {}
    for key in JOINTS:
        msg = messages[key]
        joints.update(zip(msg.name, msg.position))
        if len(msg.velocity) != len(msg.name) or not np.all(np.abs(msg.velocity) < 0.08):
            raise ValueError("unverified_joint_speed")
    imu = messages["imu"]
    up = matrix(quat(imu.orientation), [0] * 3)[2, :3]
    w = imu.angular_velocity
    if (
        imu.orientation_covariance[0] < 0
        or imu.angular_velocity_covariance[0] < 0
        or not np.linalg.norm([w.x, w.y, w.z]) < 0.05
        or not np.linalg.norm(up - model["rotation"][2]) < 0.05
        or not np.all(np.abs([joints[k] for k in model["names"]] - model["pose"]) < 0.12)
    ):
        raise ValueError("pose_mismatch")


def decode(messages, poses, ankle, params, model, j):
    verify_pose(messages, model)
    lidar = messages["lidar"]
    if lidar.header.frame_id.lstrip("/") != "livox_frame":
        raise ValueError("lidar_frame")
    h = poses["lidar"]
    xyz = MapCloudProjector._lidar(lidar) @ h[:3, :3].T + h[:3, 3]
    pairs = {"lidar": (h[:3, 3], xyz)}
    for key in CAMERAS:
        msg = messages[key]
        if msg.encoding.lower() not in ("16uc1", "mono16") or (msg.height, msg.width) != (720, 1280):
            raise ValueError("depth_format")
        depth = np.ndarray(
            (720, 1280),
            dtype=">u2" if msg.is_bigendian else "<u2",
            buffer=memoryview(msg.data),
            strides=(msg.step, 2),
        )[::8, ::8]
        info = params[key]
        pairs[key] = project(depth, info["depth_intrinsics"], info["depth_to_color"], poses[key])
    if j:
        # Register supine pelvis to the historical final-standing reference.
        return {
            key: tuple(p @ model["rotation"].T + model["root"] for p in pair)
            for key, pair in pairs.items()
        }
    plane = fit_floor(xyz)
    if abs(ankle[2] - plane[2] - 0.075) > 0.025:
        raise ValueError("ankle_height")
    return {key: standing_frame(pair, plane, ankle) for key, pair in pairs.items()}


def capture(context, model, j):
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
    from tf2_msgs.msg import TFMessage

    mounts = yaml.safe_load((PARAM / "calibration/sensor_param.yaml").read_text())
    params = {
        key: yaml.safe_load((PARAM / f"hal/{name}_depth_camera_info.yaml").read_text())
        for key, name in zip(CAMERAS, ("d415_waist_front", "d457_chest_front"))
    }
    topics = {"imu": (Imu, "/ros2/body_drive/pelvis_imu/data")}
    topics.update({k: (JointState, f"/motion/control/{k}_joint_state") for k in JOINTS})
    topics.update({k: (Image, f"/hal/{SENSORS[k]}/depth") for k in CAMERAS})
    topics["lidar"] = (PointCloud2, "/hal/neck_middle_livox_lidar/pointcloud")
    messages, tf = {}, {}

    def receive_tf(msg):
        for t in msg.transforms:
            tf[t.child_frame_id] = t

    executor = SingleThreadedExecutor(context=context)
    node = Node(
        "a3_obstacle_monitor", context=context, enable_rosout=False, start_parameter_services=False
    )
    try:
        executor.add_node(node)
        node.create_subscription(TFMessage, "/tf", receive_tf, qos_profile_sensor_data)
        for key, (cls, topic) in topics.items():
            node.create_subscription(
                cls, topic, lambda m, k=key: messages.update({k: m}), qos_profile_sensor_data
            )
        deadline = time.monotonic() + 2.5
        reason = "missing_sensor_data"
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if len(messages) != len(topics):
                continue
            try:
                poses, ankle, stamps = transforms(tf, mounts)
            except KeyError as exc:
                reason = f"missing_transform_or_parameter {exc}"
                continue
            stamps.extend(map(stamp, messages.values()))
            if synchronized(stamps, time.time()):
                return decode(messages, poses, ankle, params, model, j), min(stamps)
            reason = "unsynchronized"
        raise TimeoutError(reason)
    finally:
        executor.shutdown()
        node.destroy_node()
