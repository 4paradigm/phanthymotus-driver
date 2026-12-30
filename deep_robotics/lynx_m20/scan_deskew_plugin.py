"""Optional read-only Lynx M20 Pro card."""
from array import array
from collections import deque
from queue import Queue, Full
import struct
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.scan_deskew import correct, decode, stamp


class ScanDeskew:
    def __init__(self, nodes, config, namespace):
        self.nodes = nodes
        self.cfg = config["scan_deskew"]
        self.topics = config.get("topics", {})
        self.topic = "/" + "/".join(filter(None, [namespace.strip("/"), "lynx_m20/scan_deskew/cloud"]))
        self.lock = threading.RLock()
        self.queue = Queue(128)
        self.subs = []
        self.worker = None
        self.generation = 0
        self.running = False
        self.published = 0
        self.reset("idle")

    def reset(self, reason):
        self.scans = {}
        self.poses = {"odometry": deque(maxlen=512), "imu": deque(maxlen=1024)}
        self.status = dict(state=reason, coverage=0.)

    def get_tool(self):
        return tool("scan_deskew", "sensor", "M20 Pro 双雷达逐点运动补偿",
                    action_schema({"start": ([], "Start compensation"),
                                   "stop": ([], "Stop compensation"),
                                   "status": ([], "Read coverage and diagnostics"),
                                   "info": ([], "Read output configuration")}, {}),
                    topic_out=[{"topic": self.topic, "format": "sensor/pointcloud"}])

    def prepare_publisher(self):
        from std_msgs.msg import UInt8MultiArray
        self.message = UInt8MultiArray
        self.publisher = self.nodes.core.create_publisher(UInt8MultiArray, self.topic, 1)

    def start(self):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, PointCloud2
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        if self.worker:
            return
        try:
            for key, kind, topic, name in (
                ("front", PointCloud2, "/LIDAR/POINTS", "lidar"),
                ("rear", PointCloud2, "/LIDAR/POINTS2", "lidar_rear"),
                ("imu", Imu, "/IMU", "imu"),
                ("odometry", Odometry, "/ODOM", "odometry"),
            ):
                qos = QoSProfile(depth=2 if kind is PointCloud2 else 50,
                                 reliability=ReliabilityPolicy.BEST_EFFORT)
                self.subs.append(self.nodes.robot.create_subscription(
                    kind, self.topics.get(name, topic),
                    lambda msg, k=key: self.enqueue(k, msg), qos))
            self.worker = threading.Thread(target=self.run, daemon=True, name="scan-deskew")
            self.worker.start()
        except Exception:
            self.stop()
            raise

    def enqueue(self, key, msg):
        generation = self.generation
        if self.running:
            try:
                self.queue.put_nowait((generation, key, msg))
            except Full:
                self.generation += 1

    def run(self):
        last = self.generation
        while True:
            item = self.queue.get()
            if item is None:
                return
            generation, key, msg = item
            with self.lock:
                if generation == self.generation and self.running:
                    if last != generation:
                        self.reset("waiting")
                        last = generation
                    self.receive(key, msg)

    def stop(self):
        self.dispatch("stop", {})
        for sub in self.subs:
            self.nodes.robot.destroy_subscription(sub)
        self.subs.clear()
        if self.worker and self.worker.is_alive():
            self.queue.put(None)
            self.worker.join()
        self.worker = None

    def dispatch(self, action, args):
        with self.lock:
            if action == "stop":
                self.running = False
                self.generation += 1
                self.reset("idle")
            elif action == "start" and not self.running:
                self.reset("waiting")
                required = ("front", "rear", "imu_frame", "body_frame", "world_frame")
                if self.cfg.get("raw_confirmed") is not True or not all(self.cfg.get(k) for k in required):
                    self.status.update(state="blocked", reason="confirm raw scans and configure frames/calibration")
                else:
                    self.running = True
            elif action not in ("info", "status", "start"):
                return None
            result = dict(self.status, published=self.published, topic=self.topic,
                          frame=self.cfg.get("body_frame"))
            if "published_at" in result:
                result["age_s"] = time.monotonic() - result.pop("published_at")
                if result["age_s"] > .5:
                    result.update(state="stale", coverage=0.)
            return result

    def receive(self, key, msg):
        if not self.running:
            return
        try:
            self.ingest(key, msg)
        except Exception as exc:
            self.reset("rejected")
            self.status["reason"] = str(exc)

    def ingest(self, key, msg):
        if key in self.poses:
            samples = self.poses[key]
            t = stamp(msg)
            if samples and t <= samples[-1][0]:
                raise ValueError("non-monotonic pose clock")
            if key == "imu":
                if msg.header.frame_id != self.cfg["imu_frame"] or msg.orientation_covariance[0] < 0:
                    raise ValueError("IMU orientation unavailable or wrong frame")
                q = msg.orientation
                samples.append((t, [q.x, q.y, q.z, q.w]))
            else:
                if (msg.header.frame_id != self.cfg["world_frame"]
                        or msg.child_frame_id != self.cfg["body_frame"]):
                    raise ValueError("unexpected odometry frame")
                p = msg.pose.pose.position
                samples.append((t, [p.x, p.y, p.z]))
        else:
            self.scans[key] = decode(msg, self.cfg[key])
            self.status = dict(state="waiting_for_pair", coverage=0.)
        if len(self.scans) < 2:
            return
        ends = {k: scan[1].max() for k, scan in self.scans.items()}
        end = max(ends.values())
        if end - min(ends.values()) > .05:
            del self.scans[min(ends, key=ends.get)]
            self.status.update(state="unpaired")
            return
        if any(not samples or samples[-1][0] < end for samples in self.poses.values()):
            self.status.update(state="waiting_for_pose")
            return
        xyz, ref, coverage = correct(list(self.scans.values()), self.poses["odometry"], self.poses["imu"])
        self.scans.clear()
        packet = struct.pack("<II", 12, len(xyz)) + xyz.astype("<f4").tobytes()
        self.publisher.publish(self.message(data=array("B", packet)))
        self.published += 1
        self.status = dict(state="published", coverage=coverage, reference_s=ref,
                           points=len(xyz), published_at=time.monotonic())
