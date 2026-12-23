"""RGB, depth and VOP inputs from Agent Core's domain, and stationary snapshots.

Panther's own process lives in the robot's CycloneDDS domain 0. Canvas data is
in Agent Core's domain (42, Fast DDS), so, like ``base_servo``, a spawned child
process subscribes there and forwards messages through a bounded queue.

The snapshot logic is RealMan RM75's (``realman/rm75_6f_v/pick_place/inputs.py``):
a stationary window after settling, the first in-flight VOP result drained,
RGB-D paired within 0.2 s and scene changes restarting the window. As in RM75,
frames are timed by their DDS source timestamp, the publisher's wall clock on
this host, which is the clock VOP stamps its results with. The image header
keeps the robot's ROS timeline (``ros_domain_0``, not mapped to wall time); it
is stored only to look up the camera pose in TF. Panther's
RGB and depth are already registered and rectified to one 640x480 pinhole
camera by this driver, so no alignment step is needed and the intrinsics come
from the driver's own ``camera_info`` declaration.

Differences from the RM75 copy: ``resolve_topics`` also accepts topics the
driver publishes itself (``own_topics``), and pixels come from
``geometry.pixel``. See ``geometry.py`` on moving the shared parts to ``common/``.
"""

from __future__ import annotations

from collections import deque
import copy
import json
import math
import multiprocessing as mp
import os
import queue
import threading
import time
from uuid import uuid4
import zlib

import numpy as np

from .geometry import decode_depth

INPUT_FORMATS = ("image/depth-zlib", "image/jpeg", "data/json")
INPUT_NAMES = ("深度图像", "RGB 图像", "VOP 物品列表")
MAX_FRAME_AGE = 1.0
MAX_RGBD_SKEW = 0.2
STEADY_SECONDS = 0.6
# Depth on a clear bottle comes and goes for several frames at a time (80
# consecutive frames at 7.5 Hz, 2026-12-23): its upper half was missing in about
# half of them, the table behind showing instead, and a reflection hanging 5 cm
# in front of it showed in about 7. So a pixel takes the nearest surface that at
# least this share of the frames saw: the median lost the bottle in a third of
# the windows, the plain nearest one would keep the reflection.
DEPTH_SEEN_SHARE = 0.2
MIN_DEPTH_FRAMES = 20
MAX_DEPTH_FRAMES = 25
MAX_OBJECTS_PAYLOAD_BYTES = 256 * 1024
MAX_OBJECT_NAME_BYTES = 256
DEPTH_FORMAT = "16UC1; compressedDepth zlib"
CORE_PROFILE = "/opt/phanthy-motus/dds-local.xml"


def resolve_topics(args, own_topics=None):
    topics = args.get("input_topics") or ([args["input_topic"]] if args.get("input_topic") else [])
    if not isinstance(topics, list) or len(topics) != 3 or any(not isinstance(t, str) for t in topics):
        raise ValueError("Connect camera_color, camera_depth and VOP objects to the three inputs")
    result = []
    for suffix in ("/rgb", "/depth", "/objects"):
        candidates = [topic.strip() for topic in topics if topic.strip().endswith(suffix)]
        if len(candidates) != 1 or not candidates[0].startswith("/"):
            raise ValueError("Expected one RGB, one depth and one objects input")
        result.append(candidates[0])
    if result[2] != result[0] + "/objects":
        raise ValueError("VOP must consume the same RGB topic connected to vision_pick_and_drop")
    if own_topics is not None and tuple(result[:2]) != tuple(own_topics):
        # The intrinsics and camera pose used here belong to this driver's
        # camera; another camera's frames cannot be located with them.
        raise ValueError("RGB and depth inputs must be this Panther's camera_color and camera_depth outputs")
    return result


class ObservationTimeout(RuntimeError):
    """No usable stationary RGB-D + VOP set arrived in time; ``diagnostics`` says why."""

    def __init__(self, message, diagnostics):
        super().__init__(message)
        self.diagnostics = diagnostics


def fuse_depth(payloads, width, height):
    """Per pixel the nearest depth ``DEPTH_SEEN_SHARE`` of the frames reached, compressed like its inputs."""
    frames = np.stack([decode_depth(payload, width, height) for payload in payloads])
    # Zero means no depth: sort it behind the readings.
    frames = np.sort(np.where(frames == 0, np.uint16(0xFFFF), frames), axis=0)
    near = frames[int((len(frames) - 1) * DEPTH_SEEN_SHARE)]
    return zlib.compress(np.where(near == 0xFFFF, 0, near).astype("<u2").tobytes(), 1)


def new_diagnostics():
    """Counters filled while ``observe`` waits; returned with OBSERVATION_TIMEOUT."""
    return {"window_restarts": {"robot_moved": 0, "inputs_not_fresh": 0, "scene_changed": 0},
            "largest_motion": {}, "rgb_frames_checked": 0, "vop_results_after_settle": 0,
            "vop_results_unpaired": {"no_rgb_within_0_2_s": 0, "no_depth_within_0_2_s": 0,
                                     "too_few_depth_frames": 0, "too_old": 0}}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _put_latest(outbox, item):
    try:
        outbox.put_nowait(item)
    except queue.Full:
        try:
            outbox.get_nowait()
        except queue.Empty:
            pass
        try:
            outbox.put_nowait(item)
        except queue.Full:
            pass


def _forward(outbox, name, message, info):
    """Queue one taken message; images carry the DDS source and header stamps."""
    now = time.time()
    if name == "objects":
        _put_latest(outbox, ("objects", {"data": message.data, "received_at": now}))
        return
    source = info.get("source_timestamp") if isinstance(info, dict) else getattr(info, "source_timestamp", None)
    header = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
    _put_latest(outbox, (name, {"format": message.format, "data": bytes(message.data),
                                "frame_id": message.header.frame_id, "stamp_ns": source,
                                "header_stamp_ns": header, "received_at": now}))


def _receive(topics, domain, profile, outbox, ready, closing):
    """Child process: subscribe in Agent Core's domain and forward raw messages."""
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init(domain_id=domain)
    node = Node("panther_pick_place_inputs_" + uuid4().hex[:8],
                enable_rosout=False, start_parameter_services=False)

    # Executor callbacks drop MessageInfo, so take messages directly (as RM75
    # does) to keep each image's DDS source timestamp.
    subscriptions = [(name, kind, node.create_subscription(kind, topic, lambda _message: None,
                                                           qos_profile_sensor_data))
                     for name, kind, topic in (("rgb", CompressedImage, topics[0]),
                                               ("depth", CompressedImage, topics[1]),
                                               ("objects", String, topics[2]))]
    ready.set()
    next_graph = 0.0
    try:
        while not closing.is_set():
            took = False
            for name, kind, subscription in subscriptions:
                for _ in range(8):
                    with subscription.handle:
                        pair = subscription.handle.take_message(kind, False)
                    if pair is None:
                        break
                    took = True
                    _forward(outbox, name, *pair)
            if not took:
                closing.wait(0.01)
            if time.monotonic() >= next_graph:
                counts = [node.count_publishers(topic) for topic in topics]
                _put_latest(outbox, ("graph", counts))
                next_graph = time.monotonic() + 0.5
    finally:
        node.destroy_node()
        rclpy.shutdown()


class ObservationInputs:
    """Bounded input buffers; ``geometry()`` returns this driver's rectified camera."""

    def __init__(self, geometry, own_topics=None, receiver=None):
        self._geometry_source = geometry
        self._own_topics = own_topics
        self._receiver = receiver or _receive
        self._ctx = mp.get_context("spawn")
        self._condition = threading.Condition(threading.RLock())
        self._topics = []
        self._generation = 0
        self._buffers = {name: deque(maxlen=40) for name in ("rgb", "depth", "objects")}
        # When each stream last delivered a valid message. snapshot() discards
        # buffered frames from before its window, so readiness cannot be read
        # from the buffers: at camera rate they are empty right after a restart.
        self._last_received = {}
        self._errors = {}
        self._publishers = None
        self._session_id = uuid4().hex
        self._process = self._closing = self._outbox = None
        self._pump = None

    def topics(self):
        with self._condition:
            return [
                {"format": fmt, "desc": desc, **({"topic": self._topics[(1, 0, 2)[i]]} if self._topics else {})}
                for i, (fmt, desc) in enumerate(zip(INPUT_FORMATS, INPUT_NAMES))
            ]

    def start(self, args=None, cancel=None):
        if not args or (cancel is not None and cancel.is_set()):
            return self.info()
        topics = resolve_topics(args, self._own_topics)
        with self._condition:
            if topics == self._topics and self._process is not None and self._process.is_alive():
                return self.info()
        self.stop()
        outbox = self._ctx.Queue(maxsize=32)
        closing, ready = self._ctx.Event(), self._ctx.Event()
        process = self._ctx.Process(
            target=self._receiver,
            args=(topics, int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42")), CORE_PROFILE,
                  outbox, ready, closing),
            name="panther_pick_place_inputs", daemon=True)
        process.start()
        deadline = time.monotonic() + 8
        while not ready.wait(0.1):
            if (cancel is not None and cancel.is_set()) or time.monotonic() > deadline or not process.is_alive():
                closing.set()
                process.join(timeout=2)
                if process.is_alive():
                    process.terminate()
                if cancel is not None and cancel.is_set():
                    return self.info()
                raise RuntimeError("Observation input receiver did not start")
        with self._condition:
            self._generation += 1
            generation = self._generation
            self._topics = topics
            self._process, self._closing, self._outbox = process, closing, outbox
            self._errors.clear()
            self._publishers = None
            self._reset_frames()
        self._pump = threading.Thread(target=self._read, args=(outbox, generation),
                                      name="panther-pick-place-inputs", daemon=True)
        self._pump.start()
        return self.info()

    def stop(self):
        with self._condition:
            process, closing = self._process, self._closing
            self._process = self._closing = self._outbox = None
            self._generation += 1
            self._topics = []
            self._errors.clear()
            self._publishers = None
            self._reset_frames()
        if closing is not None:
            closing.set()
        if process is not None:
            process.join(timeout=3)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)

    def _reset_frames(self):
        self._session_id = uuid4().hex
        for buffer in self._buffers.values():
            buffer.clear()
        self._last_received.clear()
        self._condition.notify_all()

    def _read(self, outbox, generation):
        while True:
            with self._condition:
                if generation != self._generation:
                    return
            try:
                name, value = outbox.get(timeout=0.1)
            except queue.Empty:
                continue
            except (EOFError, OSError, ValueError):
                return
            if name == "graph":
                self._graph(value, generation)
            else:
                self.receive(name, value, generation)

    def _graph(self, counts, generation):
        with self._condition:
            if generation != self._generation:
                return
            if counts != self._publishers:
                if self._publishers is not None:
                    # A publisher came or went: frames from before cannot be trusted.
                    self._reset_frames()
                self._publishers = list(counts)
            if any(count > 1 for count in counts):
                self._errors["source"] = "Each observation input must have exactly one publisher"
            else:
                self._errors.pop("source", None)

    def receive(self, name, value, generation=None):
        with self._condition:
            if generation is not None and generation != self._generation:
                return
            now = time.time()
            self._expire_frames(now)
            try:
                if name in ("rgb", "depth"):
                    stamp = value.get("stamp_ns")  # DDS source timestamp: this host's wall clock
                    if type(stamp) is not int or stamp <= 0 or not -0.1 <= now - stamp / 1e9 <= MAX_FRAME_AGE:
                        raise ValueError(f"{name} frame source timestamp is stale or invalid")
                    header = value.get("header_stamp_ns")  # robot ROS timeline, for TF only
                    if type(header) is not int or header <= 0:
                        raise ValueError(f"{name} frame header timestamp is invalid")
                    payload = value.get("data")
                    if not isinstance(payload, (bytes, bytearray)) or not payload or len(payload) > 16 * 1024 * 1024:
                        raise ValueError(f"Invalid {name} payload size")
                    fmt = str(value.get("format", "")).lower()
                    if name == "rgb" and ("jpeg" not in fmt and "jpg" not in fmt or not payload.startswith(b"\xff\xd8")):
                        raise ValueError("RGB input must be JPEG")
                    if name == "depth" and value.get("format") != DEPTH_FORMAT:
                        raise ValueError("Depth input must be zlib-compressed uint16 millimetres")
                    previous = self._buffers[name]
                    if previous and stamp <= previous[-1]["stamp_ns"]:
                        return
                    entry = {"stamp_ns": stamp, "header_stamp_ns": header,
                             "received_at": value.get("received_at", now),
                             "data": bytes(payload), "frame_id": str(value.get("frame_id", ""))}
                else:
                    payload = value.get("data")
                    if (not isinstance(payload, str) or len(payload) > MAX_OBJECTS_PAYLOAD_BYTES
                            or len(payload.encode("utf-8")) > MAX_OBJECTS_PAYLOAD_BYTES):
                        raise ValueError("Invalid VOP payload size; maximum is 262144 UTF-8 bytes")
                    parsed = json.loads(payload)
                    if not isinstance(parsed, dict):
                        raise ValueError("Invalid objects payload")
                    stamp, latency, objects = parsed.get("timestamp"), parsed.get("latency_ms"), parsed.get("objects")
                    if not _finite(stamp) or not -0.1 <= now - stamp <= 5:
                        raise ValueError("VOP result timestamp is stale or invalid")
                    if not _finite(latency) or not 0 <= latency <= 5000:
                        raise ValueError("VOP result lacks a valid inference duration")
                    if not isinstance(objects, list) or len(objects) > 1000 or parsed.get("count") != len(objects):
                        raise ValueError("Invalid VOP object list")
                    for obj in objects:
                        position = obj.get("position") if isinstance(obj, dict) else None
                        if (not isinstance(position, list) or len(position) != 2
                                or any(not _finite(v) or not -1 <= v <= 1 for v in position)
                                or not isinstance(obj.get("name"), str)
                                or len(obj["name"]) > MAX_OBJECT_NAME_BYTES
                                or len(obj["name"].encode("utf-8")) > MAX_OBJECT_NAME_BYTES
                                or not _finite(obj.get("confidence"))
                                or not 0 <= obj["confidence"] <= 1):
                            raise ValueError("Invalid VOP object name (maximum 256 UTF-8 bytes), coordinates or confidence")
                    entry = {"timestamp": stamp, "latency_ms": latency, "count": len(objects),
                             "objects": [{key: obj[key] for key in ("name", "position", "confidence")}
                                         for obj in objects], "received_at": now}
                self._buffers[name].append(entry)
                self._last_received[name] = entry["received_at"]
                self._errors.pop(name, None)
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError, RecursionError) as exc:
                self._errors[name] = str(exc)
            self._condition.notify_all()

    def _expire_frames(self, now):
        if any(values and now - values[-1]["stamp_ns"] / 1e9 > MAX_FRAME_AGE
               for name, values in self._buffers.items() if name in ("rgb", "depth")):
            self._reset_frames()

    def info(self):
        with self._condition:
            now = time.time()
            self._expire_frames(now)
            missing = [name for name in self._buffers
                       if name not in self._last_received
                       or now - self._last_received[name] > (5 if name == "objects" else MAX_FRAME_AGE)]
            error = next(iter(self._errors.values()), None)
            if not self._topics:
                error = "Connect RGB, depth and VOP inputs and start the card"
            elif self._process is not None and not self._process.is_alive():
                error = "Observation input receiver stopped; restart the card"
            return {"state": "error" if error else "starting" if missing else "running",
                    "fresh": not error and not missing, "error": error, "missing": missing,
                    "topic_in": self.topics()}

    def identity(self):
        with self._condition:
            self._expire_frames(time.time())
            return {"topics": list(self._topics), "session_id": self._session_id}

    def geometry(self):
        """The rectified camera from this driver's own camera_info declaration."""
        declaration = self._geometry_source()
        if not isinstance(declaration, dict) or declaration.get("K") is None:
            raise RuntimeError("Camera geometry is not ready; start camera_color and camera_depth")
        vendor = declaration.get("vendor") or {}
        if vendor.get("registration") != "registered_rectified" or not vendor.get("frame_id"):
            raise RuntimeError("Camera RGB-D registration is not ready")
        return {"K": [float(v) for v in declaration["K"]], "width": int(declaration["width"]),
                "height": int(declaration["height"]), "frame_id": str(vendor["frame_id"])}

    @staticmethod
    def _thumbnail(payload):
        import cv2

        rgb = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if rgb is None:
            raise ValueError("RGB JPEG cannot be decoded")
        return cv2.resize(rgb, (160, 120), interpolation=cv2.INTER_AREA).astype(np.int16), rgb.shape

    def snapshot(self, after, cancel, check, deadline=None, diagnostics=None):
        """Wait for a stationary RGB-D pair and a VOP result started after it settled.

        ``check`` returns False while the robot moves or inputs are stale (it
        records why in ``diagnostics``). Past ``deadline`` (``time.time()``
        seconds) this raises ObservationTimeout with the counters.
        """
        stats = diagnostics if diagnostics is not None else new_diagnostics()
        unpaired = {reason: set() for reason in stats["vop_results_unpaired"]}
        source = self.identity()
        first_detection = baseline = None
        checked_stamp = 0
        restarts = 0
        while True:
            if cancel.is_set():
                raise RuntimeError("Observation cancelled")
            if deadline is not None and time.time() > deadline:
                for reason, stamps in unpaired.items():
                    stats["vop_results_unpaired"][reason] = len(stamps)
                raise ObservationTimeout(
                    "No stationary RGB-D frame with a matching VOP result arrived in time; see diagnostics",
                    stats)
            if check() is False:
                # Pose/input readiness recovered or is still settling. Discard
                # the entire old window, including its in-flight detections.
                after = time.time() + 0.15
                first_detection = baseline = None
                restarts += 1
                cancel.wait(0.05)
                continue
            with self._condition:
                for name, values in self._buffers.items():
                    while values and (values[0]["timestamp"] if name == "objects"
                                      else values[0]["stamp_ns"] / 1e9) <= after:
                        values.popleft()
                buffers = {key: list(values) for key, values in self._buffers.items()}
                identity = self.identity()
            if identity != source:
                raise RuntimeError("Observation input source changed")
            for frame in buffers["rgb"]:
                stamp = frame["stamp_ns"] / 1e9
                if stamp <= after or stamp <= checked_stamp:
                    continue
                thumb, _ = self._thumbnail(frame["data"])
                if baseline is None:
                    baseline = thumb
                elif np.mean(np.abs(thumb - baseline) > 20) > 0.005:
                    after, baseline, first_detection = stamp, thumb, None
                    restarts += 1
                    stats["window_restarts"]["scene_changed"] += 1
                stats["rgb_frames_checked"] += 1
                checked_stamp = stamp
            detections = [d for d in buffers["objects"] if d["timestamp"] - d["latency_ms"] / 1000 > after]
            stats["vop_results_after_settle"] = len(detections)
            if detections and first_detection is None:
                # Drain an inference/queued frame that may predate settling.
                first_detection = detections[0]["timestamp"]
            restart = False
            for objects in reversed(detections):
                started = objects["timestamp"] - objects["latency_ms"] / 1000
                if first_detection is None or started <= first_detection or started < after + STEADY_SECONDS:
                    continue
                candidates = [rgb for rgb in buffers["rgb"] if rgb["stamp_ns"] / 1e9 > after
                              and abs(rgb["stamp_ns"] / 1e9 - started) <= MAX_RGBD_SKEW]
                if not candidates:
                    unpaired["no_rgb_within_0_2_s"].add(objects["timestamp"])
                for rgb in sorted(candidates, key=lambda r: abs(r["stamp_ns"] / 1e9 - started)):
                    depths = [d for d in buffers["depth"] if d["stamp_ns"] / 1e9 > after
                              and abs(d["stamp_ns"] - rgb["stamp_ns"]) / 1e9 <= MAX_RGBD_SKEW]
                    if not depths:
                        unpaired["no_depth_within_0_2_s"].add(objects["timestamp"])
                        continue
                    depth = min(depths, key=lambda d: abs(d["stamp_ns"] - rgb["stamp_ns"]))
                    if time.time() - objects["timestamp"] > 1 or time.time() - rgb["stamp_ns"] / 1e9 > MAX_FRAME_AGE:
                        unpaired["too_old"].add(objects["timestamp"])
                        continue
                    geometry = self.geometry()
                    for frame in (rgb, depth):
                        if frame["frame_id"] != geometry["frame_id"]:
                            raise ValueError("Image frame does not match the camera calibration")
                    _, shape = self._thumbnail(rgb["data"])
                    if shape != (geometry["height"], geometry["width"]):
                        raise ValueError("RGB dimensions do not match the camera calibration")
                    window = [d for d in buffers["depth"] if d["stamp_ns"] / 1e9 > after
                              and d["frame_id"] == geometry["frame_id"]][-MAX_DEPTH_FRAMES:]
                    if len(window) < MIN_DEPTH_FRAMES:
                        unpaired["too_few_depth_frames"].add(objects["timestamp"])
                        continue
                    fused = fuse_depth([d["data"] for d in window], geometry["width"], geometry["height"])
                    if check() is False:
                        after = time.time() + 0.15
                        first_detection = baseline = None
                        restarts += 1
                        restart = True
                        break
                    if self.identity() != identity:
                        raise RuntimeError("Observation input source changed")
                    return {
                        "jpeg": rgb["data"], "depth_zlib": fused,
                        "captured_at": rgb["stamp_ns"] / 1e9, "depth_captured_at": depth["stamp_ns"] / 1e9,
                        "rgb_stamp_ns": rgb["stamp_ns"], "depth_stamp_ns": depth["stamp_ns"],
                        "rgb_header_stamp_ns": rgb["header_stamp_ns"],
                        "depth_header_stamp_ns": depth["header_stamp_ns"],
                        "frame_id": geometry["frame_id"],
                        "width": geometry["width"], "height": geometry["height"],
                        "intrinsics": {"K": list(geometry["K"]), "model": "pinhole", "D": [0.0] * 5},
                        "depth_scale_m": 0.001,
                        "input_identity": identity,
                        "objects": copy.deepcopy(objects["objects"]),
                        "objects_timestamp": objects["timestamp"],
                        "synchronization": {
                            "mode": "stationary_window",
                            "timestamp_source": "dds_source_timestamp",
                            "capture_time_approximate": True,
                            "settled_after": after,
                            "window_restarts": restarts,
                            "depth_frames": len(window),
                            "rgb_depth_skew_ms": abs(rgb["stamp_ns"] - depth["stamp_ns"]) / 1e6,
                        },
                    }
                if restart:
                    break
            cancel.wait(0.05)
