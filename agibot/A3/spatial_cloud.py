"""Project timestamped A3 sensor samples to the map frame before rendering."""
import math
import struct
import time

import numpy as np

# Source stamp in seconds followed by little-endian XYZ float32 triples.
STAMP = struct.Struct("<d")
SOURCES = ("lidar", "depth")


class MapCloudProjector:
    def __init__(self, node, emit, qos, camera_info_topic, odometry=None):
        from sensor_msgs.msg import CameraInfo
        from tf2_ros import Buffer, TransformListener

        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        self.odometry = odometry
        self.emit = emit
        self.calibrations = {}
        topics = [camera_info_topic] if camera_info_topic else [
            "/hal/chest_front_d457_camera/camera_info", "/hal/chest_front_d457_camera/depth/camera_info"]
        self.info_subs = [node.create_subscription(CameraInfo, topic, self._camera_info, qos)
                          for topic in topics]
        self.next_frame = {}
        self.next_log = {}
        self.logger = node.get_logger()

    def _camera_info(self, msg):
        self.calibrations[(msg.header.frame_id, msg.width, msg.height)] = msg

    def observe(self, source, msg):
        from rclpy.time import Time

        now = time.monotonic()
        if now < self.next_frame.get(source, 0):
            return
        self.next_frame[source] = now + 0.3
        try:
            stamp = Time.from_msg(msg.header.stamp)
            if not stamp.nanoseconds:
                raise ValueError("missing sensor timestamp")
            frame = msg.header.frame_id.lstrip("/")
            points = self._depth(msg) if source == "depth" else self._lidar(msg)
            if frame != "map":
                points = self._to_map(frame, stamp, points)
            packet = STAMP.pack(stamp.nanoseconds / 1e9) + points.astype("<f4").tobytes()
            self.emit(source, packet)
        except Exception as exc:
            # Sensor calibration or TF may still be starting. Never publish a
            # sensor-frame sample as map XYZ, or interrupt the normal media relay.
            if now >= self.next_log.get(source, 0):
                self.logger.warning(f"spatial_map {source}: {exc}")
                self.next_log[source] = now + 15

    def _to_map(self, frame, stamp, points):
        from rclpy.duration import Duration
        from tf2_ros import TransformException

        def transform_to(target):
            tf = self.buffer.lookup_transform(target, frame, stamp, timeout=Duration(seconds=0.06)).transform
            q, t = tf.rotation, tf.translation
            return self.transform(points, (q.x, q.y, q.z, q.w), (t.x, t.y, t.z))

        try:
            return transform_to("map")
        except TransformException:
            # A3 also exposes map->body via SLAM Odometry on a separate DDS
            # profile. Only combine it with a time-matched sensor->body TF.
            sample = self.odometry() if self.odometry else None
            if (not sample or len(sample) != 12 or sample[1].lstrip("/") != "map"
                    or not sample[10] or abs(sample[2] + sample[3] * 1e-9 - stamp.nanoseconds * 1e-9) > 0.20):
                raise
            body = sample[10].lstrip("/")
            body_points = points if body == frame else transform_to(body)
            return self.transform(body_points, sample[6:10], (sample[4], sample[5], sample[11]))

    @staticmethod
    def transform(points, quaternion, translation):
        norm = math.hypot(*quaternion)
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError("invalid sensor transform")
        axis = np.array(quaternion[:3]) / norm
        cross = 2 * np.cross(axis, points)
        return points + quaternion[3] / norm * cross + np.cross(axis, cross) + translation

    @staticmethod
    def _lidar(msg):
        fields = {f.name: f for f in msg.fields}
        axes = ("x", "y", "z")
        if any(fields[k].datatype != 7 for k in axes):
            raise ValueError("expected float32 XYZ")
        dtype = np.dtype(dict(names=axes, formats=[">f4" if msg.is_bigendian else "<f4"] * 3,
                              offsets=[fields[k].offset for k in axes], itemsize=msg.point_step))
        raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=memoryview(msg.data),
                         strides=(msg.row_step, msg.point_step))
        sampled = raw.ravel()[::max(1, math.ceil(raw.size / 6000))]
        xyz = np.column_stack([sampled[k] for k in axes])
        valid = np.isfinite(xyz).all(axis=1)
        if msg.header.frame_id.lstrip("/") != "map":
            distance = np.linalg.norm(xyz, axis=1)
            valid &= (distance >= 0.35) & (distance <= 12)
        return xyz[valid]

    def _depth(self, msg):
        info = self.calibrations.get((msg.header.frame_id, msg.width, msg.height))
        if info is None or min(info.k[0], info.k[4]) <= 0:
            raise ValueError("waiting for matching chest depth CameraInfo")
        formats = {"16UC1": ("u2", 0.001), "32FC1": ("f4", 1.0)}
        fmt, scale = formats[msg.encoding]
        dtype = np.dtype((">" if msg.is_bigendian else "<") + fmt)
        depth = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=memoryview(msg.data),
                           strides=(msg.step, dtype.itemsize))
        step = max(1, math.ceil(math.sqrt(depth.size / 5000)))
        v, u = np.mgrid[:msg.height:step, :msg.width:step]
        z = depth[::step, ::step].astype(np.float32) * scale
        valid = np.isfinite(z) & (z >= 0.25) & (z <= 6)
        u, v, z = u[valid], v[valid], z[valid]
        if len(z) and any(info.d):
            import cv2
            pixels = np.column_stack((u, v)).astype(np.float32).reshape(-1, 1, 2)
            k = np.asarray(info.k).reshape(3, 3)
            undistort = (cv2.fisheye.undistortPoints if info.distortion_model == "equidistant"
                         else cv2.undistortPoints)
            xy = undistort(pixels, k, np.asarray(info.d)).reshape(-1, 2)
            return np.column_stack((xy * z[:, None], z))
        return np.column_stack(((u - info.k[2]) * z / info.k[0],
                                (v - info.k[5]) * z / info.k[4], z))
