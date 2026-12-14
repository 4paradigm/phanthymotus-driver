#!/usr/bin/env python3
"""A3 host-side Jazzy -> Humble media relay.

This process deliberately deserializes the robot's large FastDDS samples while
running against the robot's Jazzy installation.  Only small frontend payloads
cross into the Humble domain: JPEG/depth-zlib images and the compact pointcloud
packet used by Phanthy Motus.
"""
from __future__ import annotations

import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import signal
import struct
import threading
import time
import zlib

try:
    from common import logsafe
except ImportError:
    try:
        import logsafe
    except ImportError:
        logsafe = None
if logsafe is not None:
    logsafe.install()

# Must match cameras.STREAMS (robot_topic per key). This file is copied onto the
# host and run with the host's Python, where cameras.py is not importable, so
# the list is duplicated here; tests/test_cameras.py checks that they agree.
CAMERAS = {
    "head_left_fisheye": "/hal/head_left_fisheye_camera/rgb",
    "head_right_fisheye": "/hal/head_right_fisheye_camera/rgb",
    "head_rear_fisheye": "/hal/head_rear_fisheye_camera/rgb",
    "head_stereo_left_fisheye": "/hal/head_stereo_left_fisheye_camera/rgb",
    "head_stereo_right_fisheye": "/hal/head_stereo_right_fisheye_camera/rgb",
    "armpit_right_fisheye": "/hal/armpit_right_fisheye_camera/rgb",
    "chest_front_d457_rgb": "/hal/chest_front_d457_camera/rgb",
    "chest_front_d457_depth": "/hal/chest_front_d457_camera/depth",
    "waist_front_d415_rgb": "/hal/waist_front_d415_camera/rgb",
    "waist_front_d415_depth": "/hal/waist_front_d415_camera/depth",
}

# The relay runs on the host, but inherits this environment from the driver
# container. All configured inputs are subscribed at startup. Each stream has
# a one-slot latest-frame queue and a bounded output rate, so an absent or slow
# camera cannot block the rest of the media lanes.
_requested = {item.strip() for item in os.environ.get(
    "A3_RELAY_STREAMS",
    ",".join(CAMERAS),
).split(",") if item.strip()}
CAMERAS = {key: topic for key, topic in CAMERAS.items() if key in _requested}

_control_file = os.environ.get(
    "A3_RELAY_CONTROL_FILE", "/opt/phanthy-motus/data/a3-relay/active_streams"
)
_default_active = {item.strip() for item in os.environ.get(
    "A3_RELAY_ACTIVE_STREAMS",
    "",
).split(",") if item.strip()}

# Recording-quality profile requested by the driver card. The card writes a
# small JSON file before a take / photo and removes it afterwards; the relay
# polls it with the same 0.25 s cadence as the control file. Values are clamped
# here, so a malformed file can never push a stream above the panel's native
# resolution or at absurd rates.
_hq_file = os.environ.get(
    "A3_RELAY_HQ_FILE", "/opt/phanthy-motus/data/a3-relay/hq_request.json"
)
DEFAULT_MAX_DIMENSION = 384
DEFAULT_QUALITY = 30
DEFAULT_FPS = 6.0
PROFILE_LIMITS = {
    "max_dimension": (256, 1280),
    "quality": (10, 90),
    "fps": (1.0, 20.0),
}


def _active_streams():
    """Return the camera streams currently enabled via the control file.

    A raw DDS subscription exists only while its stream is active: the spin
    loop in `_media_all` creates it on start and destroys it on stop. An empty
    control file means no camera card is running. Before the driver creates the
    file, fall back to `A3_RELAY_ACTIVE_STREAMS` (default empty).
    """
    try:
        with open(_control_file, encoding="utf-8") as handle:
            requested = {line.strip() for line in handle if line.strip()}
        return requested & set(CAMERAS)
    except OSError:
        return _default_active & set(CAMERAS)


def _sync_camera_subscriptions(node, subscriptions, wanted, make_subscription):
    """Reconcile raw ROS subscriptions with `wanted` stream keys.

    Call only from the thread that spins `node`'s executor: destroying a
    subscription from any other thread races the wait-set build and crashed the
    relay on the A3 (`InvalidHandle: ... destruction was requested`).
    """
    target = set(wanted) & set(CAMERAS)
    for key in sorted(set(subscriptions) - target):
        try:
            node.destroy_subscription(subscriptions.pop(key))
        except Exception as exc:
            print(f"[relay] failed to destroy subscription key={key}: {exc}", flush=True)
        print(f"[relay] raw subscription stopped key={key}", flush=True)
    for key in sorted(target - set(subscriptions)):
        subscriptions[key] = make_subscription(key)
        print(f"[relay] raw subscription enabled key={key}", flush=True)


def _next_due(keys, active, pending, last_emit, now, min_interval):
    """The due stream encoded longest ago, so no stream on a busy worker starves.

    Taking the first due key in a fixed order starved the last one on a
    saturated worker (waist_front_d415_depth went dark with ten cards open).
    """
    due = [k for k in keys if k in active and pending[k] is not None
           and now - last_emit[k] >= min_interval(k)]
    return min(due, key=last_emit.__getitem__, default=None)


def _spin_once_tolerant(executor, timeout_sec=0.05):
    """One executor step that survives a take on a just-destroyed subscription."""
    try:
        executor.spin_once(timeout_sec=timeout_sec)
    except Exception as exc:
        if type(exc).__name__ != "InvalidHandle":
            raise
        print(f"[relay] dropped callback of a destroyed subscription: {exc}", flush=True)


# README_dev § Depth Rendering: image/depth-zlib is a fixed 640x480 uint16
# payload with no shape in the message. Must match cameras.DEPTH_CONTRACT.
DEPTH_CONTRACT = (640, 480)

# Native size of each raw input, for the driver's camera_info. The relay is the
# only process that sees the raw frames, so it writes them where the driver can
# read them: the same host directory as the control file, which the driver
# container mounts at the same path.
_source_sizes_file = os.environ.get(
    "A3_RELAY_SOURCE_SIZES_FILE",
    os.path.join(os.path.dirname(_control_file), "source_sizes.json"),
)
_source_sizes = {}
_source_sizes_lock = threading.Lock()
_source_sizes_failed = []

_status_lock = threading.Lock()
_status_failed = []
HEARTBEAT_INTERVAL = 1.5

DEFAULT_MAX_DIMENSION = 384
DEFAULT_JPEG_QUALITY = 30
DEFAULT_MAX_FPS = 6.0


def _parse_env(name, default, cast, minimum=None, maximum=None):
    raw = os.environ.get(name)
    if raw is None or not str(raw).strip():
        return default
    try:
        value = cast(str(raw).strip())
    except ValueError:
        return default
    if minimum is not None and value < minimum:
        return default if cast is float else minimum
    if maximum is not None and value > maximum:
        return maximum
    return value


def _preview_config():
    """Runtime preview encoding parameters from environment variables."""
    return {
        "max_dimension": _parse_env("A3_RELAY_MAX_DIMENSION", DEFAULT_MAX_DIMENSION, int, minimum=0),
        "jpeg_quality": _parse_env("A3_RELAY_JPEG_QUALITY", DEFAULT_JPEG_QUALITY, int, minimum=1, maximum=100),
        "max_fps": _parse_env("A3_RELAY_MAX_FPS", DEFAULT_MAX_FPS, float, minimum=0.1),
    }


def _write_status(active_keys, emitted, failures, preview=None, path=None):
    """Atomically publish relay heartbeat and per-stream counters for the driver."""
    import json

    target = path or os.environ.get(
        "A3_RELAY_STATUS_FILE",
        os.path.join(os.path.dirname(_control_file), "status.json"),
    )
    payload = {
        "version": 1,
        "pid": os.getpid(),
        "timestamp": time.time(),
        "active_streams": sorted(active_keys),
        "preview": dict(preview if preview is not None else _preview_config()),
        "streams": {
            key: {
                "emitted": int(emitted.get(key, 0)),
                "failures": int(failures.get(key, 0)),
            }
            for key in CAMERAS
        },
    }
    temporary = f"{target}.tmp.{os.getpid()}"
    with _status_lock:
        try:
            os.makedirs(os.path.dirname(target), exist_ok=True)
            with open(temporary, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
            os.replace(temporary, target)
            return True
        except OSError as exc:
            if not _status_failed:
                _status_failed.append(True)
                print(f"[relay] cannot write {target}: {exc}", flush=True)
            return False


def _depth_to_contract(depth):
    """Resize a (height, width) uint16 depth image to DEPTH_CONTRACT.

    Nearest neighbour, never interpolation: averaging two depths across an
    object edge invents a surface between them. The whole frame is stretched,
    not cropped, so the horizontal field of view is unchanged.
    """
    import numpy as np
    height, width = depth.shape
    out_w, out_h = DEPTH_CONTRACT
    if (width, height) == (out_w, out_h):
        return depth
    rows = (np.arange(out_h) * height) // out_h
    cols = (np.arange(out_w) * width) // out_w
    return depth[rows[:, None], cols]


def _record_source_size(key, width, height):
    """Publish a stream's native size to the shared file, only when it changes."""
    import json
    size = [int(width), int(height)]
    with _source_sizes_lock:
        if _source_sizes.get(key) == size:
            return
        _source_sizes[key] = size
        payload = {"version": 1, "sizes": dict(_source_sizes)}
        temporary = f"{_source_sizes_file}.tmp.{os.getpid()}"
        try:
            os.makedirs(os.path.dirname(_source_sizes_file), exist_ok=True)
            with open(temporary, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
            os.replace(temporary, _source_sizes_file)
            print(f"[relay] source size key={key} size={size[0]}x{size[1]}", flush=True)
        except OSError as exc:
            if not _source_sizes_failed:
                _source_sizes_failed.append(True)
                print(f"[relay] cannot write {_source_sizes_file}: {exc}", flush=True)


def _map_cloud_active():
    """True while the driver's spatial_map card runs (it adds `map_cloud` to the control file)."""
    try:
        with open(_control_file, encoding="utf-8") as handle:
            return any(line.strip() == "map_cloud" for line in handle)
    except OSError:
        return False


def _read_profiles(now=None):
    """Return the requested per-stream encoding profiles.

    Missing, stale or malformed requests mean "use the preview defaults": the
    recorder already falls back to preview when the first frame is not wide
    enough, and a crashed card must never leave the relay in a heavy profile.
    """
    try:
        with open(_hq_file, "r", encoding="utf-8") as handle:
            request = json.load(handle)
    except (OSError, ValueError):
        return {}
    if not isinstance(request, dict):
        return {}
    try:
        expires = float(request.get("expires_at") or 0)
    except (TypeError, ValueError):
        return {}
    if expires <= (time.time() if now is None else now):
        return {}
    streams = request.get("streams")
    if not isinstance(streams, dict):
        return {}
    profiles = {}
    for key, spec in streams.items():
        if key not in CAMERAS or not isinstance(spec, dict):
            continue
        profile = {}
        for field, (low, high) in PROFILE_LIMITS.items():
            value = spec.get(field)
            if value is None:
                continue
            try:
                number = float(value)
            except (TypeError, ValueError):
                continue
            if not low <= number <= high:
                continue
            profile[field] = int(number) if field != "fps" else number
        if profile:
            profiles[key] = profile
    return profiles


def _profile_or_default(profiles, key):
    profile = profiles.get(key) or {}
    return {
        "max_dimension": profile.get("max_dimension", _preview_config()["max_dimension"]),
        "quality": profile.get("quality", _preview_config()["jpeg_quality"]),
        "fps": profile.get("fps", _preview_config()["max_fps"]),
    }


def _encode_image(msg, key, profile=None, *, preview=None):
    from sensor_msgs.msg import CompressedImage
    profile = profile or {}
    out = CompressedImage()
    if key.endswith("_depth"):
        import numpy as np
        width, height = int(msg.width), int(msg.height)
        step = int(msg.step or width * 2)
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        rows = raw[:step * height].reshape(height, step)[:, :width * 2]
        # NumPy 1.21 要求字节数组连续，才能重解释为 16 位像素。
        depth = np.ascontiguousarray(rows).view(np.uint16).reshape(height, width)
        _record_source_size(key, width, height)
        depth = _depth_to_contract(depth)
        out.format = "16UC1; compressedDepth zlib"
        out.data = list(zlib.compress(np.ascontiguousarray(depth).tobytes(), 1))
    else:
        import cv2
        import numpy as np
        width, height = int(msg.width), int(msg.height)
        step = int(msg.step or width * 3)
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        image = raw[:step * height].reshape(height, step)[:, :width * 3].reshape(height, width, 3)
        _record_source_size(key, width, height)
        if str(msg.encoding) == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        # Full-resolution JPEG encoding for all ten camera streams saturates the ADU
        # CPU and makes every callback arrive in bursts.  The dashboard only
        # needs a preview stream; bound the largest dimension before encoding.
        # Recording overrides preview defaults for the requested stream.
        cfg = preview if preview is not None else _preview_config()
        max_dimension = int(profile.get("max_dimension", cfg["max_dimension"]))
        quality = int(profile.get("quality", cfg["jpeg_quality"]))
        largest = max(image.shape[:2])
        if max_dimension > 0 and largest > max_dimension:
            scale = max_dimension / float(largest)
            image = cv2.resize(image, (max(1, int(image.shape[1] * scale)),
                                       max(1, int(image.shape[0] * scale))),
                               interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            return None
        out.format = "jpeg"
        out.data = encoded.tobytes()
    out.header = msg.header
    return out


def _encode_cloud(msg):
    from std_msgs.msg import UInt8MultiArray
    import numpy as np
    fields = {field.name: field for field in msg.fields}
    if not all(name in fields for name in ("x", "y", "z")):
        return None
    # PointCloud2 is normally dense and little-endian. A per-point Python loop
    # stalls the relay callback for tens of milliseconds and turns a 10 Hz
    # Livox stream into visible bursts. Build one structured view and stride
    # sample it in C/NumPy; retain a defensive scalar fallback for unusual
    # row/point layouts.
    try:
        count = int(msg.height) * int(msg.width)
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        if int(msg.row_step) == int(msg.point_step) * int(msg.width):
            dtype = np.dtype({"names": ["x", "y", "z"],
                              "formats": ["<f4", "<f4", "<f4"],
                              "offsets": [fields[n].offset for n in ("x", "y", "z")],
                              "itemsize": int(msg.point_step)})
            view = np.ndarray((count,), dtype=dtype, buffer=raw[:count * int(msg.point_step)])
            points = np.column_stack((view["x"], view["y"], view["z"]))
            if len(points) > 20000:
                points = points[::max(1, len(points) // 20000)][:20000]
            points = points[np.isfinite(points).all(axis=1)]
        else:
            raise ValueError("non-dense PointCloud2 layout")
    except (ValueError, TypeError, IndexError):
        points = []
        data = bytes(msg.data)
        for row in range(int(msg.height)):
            for col in range(int(msg.width)):
                base = row * int(msg.row_step) + col * int(msg.point_step)
                try:
                    xyz = tuple(float(np.frombuffer(data, dtype=np.float32, count=1, offset=base + fields[n].offset)[0]) for n in ("x", "y", "z"))
                except (ValueError, IndexError):
                    continue
                if all(np.isfinite(xyz)):
                    points.append(xyz)
                if len(points) >= 20000:
                    break
            if len(points) >= 20000:
                break
        points = np.asarray(points, dtype=np.float32)
    points = np.asarray(points, dtype=np.float32)
    # The dashboard's sensor/pointcloud renderer maps its vertical axis as
    # y=-z.  Normalize the ROS lidar convention here so the rendered cloud is
    # upright instead of vertically mirrored.
    if len(points):
        points[:, 2] *= -1.0
    out = UInt8MultiArray()
    out.data = list(struct.pack("<II", 12, len(points)) + points.astype("<f4", copy=False).tobytes())
    return out


def _check_image_dependencies():
    """Fail before announcing relay readiness if host image codecs are absent."""
    try:
        import cv2
        import numpy
    except ImportError as exc:
        raise RuntimeError(
            "host Python is missing numpy/OpenCV; the container's pip packages "
            "are not visible to the host-root Jazzy relay") from exc
    cv2.setNumThreads(1)
    print(f"[relay] host image dependencies ready numpy={numpy.__version__} "
          f"opencv={cv2.__version__}", flush=True)


def _media_one(key, topic, msg_type, node=None, publisher=None, callback_group=None):
    """Subscribe and convert one raw stream in one Jazzy process.

    Keeping the raw sample inside the callback avoids a second serialization,
    a multiprocessing feeder queue, and a second deserialization before the
    converted (small) sample reaches the domain bridge.
    """
    os.environ["ROS_DOMAIN_ID"] = "232"
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2
    from std_msgs.msg import UInt8MultiArray
    owns_node = node is None
    if owns_node:
        rclpy.init()
        node = Node(f"a3_jazzy_media_relay_{key}")
    output_topic = f"/agibot_a3/{'lidar_cloud' if key == 'lidar_cloud' else 'camera_' + key}"
    output_type = UInt8MultiArray if key == "lidar_cloud" else CompressedImage
    if publisher is None:
        publisher = node.create_publisher(output_type, output_topic, 1)
    received = 0

    def push(msg):
        nonlocal received
        try:
            received += 1
            if received == 1:
                print(f"[relay] input received key={key}", flush=True)
            if key == "lidar_cloud":
                output = _encode_cloud(msg)
            else:
                output = _encode_image(msg, key)
            if output is not None:
                publisher.publish(output)
        except Exception as exc:
            print(f"[relay] input failed key={key}: {type(exc).__name__}: {exc!r}", flush=True)
    kwargs = {"callback_group": callback_group} if callback_group is not None else {}
    node.create_subscription(msg_type, topic, push, qos_profile_sensor_data, **kwargs)
    print(f"[relay] Jazzy input ready key={key} topic={output_topic} domain=232", flush=True)
    if owns_node:
        rclpy.spin(node)


def _media_all():
    """One Jazzy participant with concurrent callbacks for all raw streams.

    A participant per camera made the ADU spend most of its CPU in DDS and
    Python process management.  OpenCV releases the GIL while encoding, so a
    multi-threaded executor retains parallel conversion without thirteen DDS
    participants or thirteen interpreter processes.
    """
    os.environ["ROS_DOMAIN_ID"] = "232"
    import rclpy
    from rclpy.node import Node
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2
    from std_msgs.msg import UInt8MultiArray

    rclpy.init()
    node = Node("a3_jazzy_media_relay")
    group = ReentrantCallbackGroup()
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    projector = None
    try:
        from spatial_cloud import MapCloudProjector, SOURCES
        cloud_pubs = {s: node.create_publisher(UInt8MultiArray, f"/agibot_a3/map_cloud/{s}", qos)
                      for s in SOURCES}

        def emit_cloud(source, packet):
            from array import array
            out = UInt8MultiArray()
            out.data = array("B", packet)
            cloud_pubs[source].publish(out)

        def odometry():
            path = Path("/opt/phanthy-motus/data/a3-relay/localization.json")
            return json.loads(path.read_text(encoding="utf-8")) if path.exists() else None

        projector = MapCloudProjector(node, emit_cloud, qos, os.environ.get(
            "A3_DEPTH_INFO_TOPIC"), odometry)
    except ImportError as exc:
        print(f"[relay] map cloud unavailable: {exc}", flush=True)
    last_emit = {key: 0.0 for key in CAMERAS}
    received = {key: 0 for key in CAMERAS}
    emitted = {key: 0 for key in CAMERAS}
    failures = {key: 0 for key in CAMERAS}
    failure_lock = threading.Lock()
    pending = {key: None for key in CAMERAS}
    subscriptions = {}
    sync_request = [None]
    subscriptions_lock = threading.Lock()
    pending_lock = threading.Lock()
    wake = threading.Condition(pending_lock)
    # The callback only replaces a pointer. JPEG work never runs in the DDS
    # callback, so a slow encoder cannot block discovery or state delivery.
    # Ten raw 30 FPS cameras cannot all be JPEG encoded at full rate on the
    # ADU CPU. Keep a fresh latest-frame preview at a bounded rate per stream;
    # the one-slot pending map means this never accumulates latency.
    preview = _preview_config()
    profiles = {}
    active_state = {"keys": _active_streams(), "checked": 0.0,
                    "heartbeat": 0.0, "map_cloud": False}

    def min_interval(key):
        return 1.0 / float((profiles.get(key) or {}).get("fps", preview["max_fps"]))

    def log_frame_failure(key, exc):
        with failure_lock:
            failures[key] += 1
            count = failures[key]
        if count == 1 or count % 100 == 0:
            print(f"[relay] frame failed key={key} count={count}: "
                  f"{type(exc).__name__}: {exc!r}", flush=True)

    worker_count = 3

    def _make_subscription(key):
        topic = CAMERAS[key]
        def push(msg, stream_key=key):
            try:
                received[stream_key] += 1
                if received[stream_key] == 1 or received[stream_key] % 300 == 0:
                    print(f"[relay] input received key={stream_key} count={received[stream_key]}", flush=True)
                width = int(getattr(msg, "width", 0) or 0)
                height = int(getattr(msg, "height", 0) or 0)
                if width > 0 and height > 0 and _source_sizes.get(stream_key) != [width, height]:
                    _record_source_size(stream_key, width, height)
                with wake:
                    if stream_key in active_state["keys"]:
                        pending[stream_key] = msg
                        wake.notify()
            except Exception as exc:
                log_frame_failure(stream_key, exc)
        return node.create_subscription(Image, topic, push, qos, callback_group=group)

    def sync_subscriptions(active):
        """Hand the wanted set to the spin loop, the only thread that may apply it."""
        with subscriptions_lock:
            sync_request[0] = set(active)

    def worker(worker_index):
        keys = [key for index, key in enumerate(CAMERAS) if index % worker_count == worker_index]
        while rclpy.ok():
            sync_target = None
            emit_heartbeat = False
            heartbeat_keys = None
            msg = None
            stream_key = None
            with wake:
                while msg is None and sync_target is None and not emit_heartbeat and rclpy.ok():
                    now = time.monotonic()
                    if now - active_state["checked"] >= 0.25:
                        # The control file is intentionally polled at low rate;
                        # DDS callbacks stay non-blocking and frame freshness is
                        # still bounded by one preview interval.
                        current = _active_streams()
                        active_state["map_cloud"] = _map_cloud_active()
                        profiles.clear()
                        profiles.update(_read_profiles(now=time.time()))
                        if current != active_state["keys"]:
                            print(f"[relay] camera streams active={sorted(current)}", flush=True)
                        active_state["keys"] = current
                        active_state["checked"] = now
                        for inactive in set(CAMERAS) - current:
                            pending[inactive] = None
                        sync_target = current
                        break
                    if now - active_state["heartbeat"] >= HEARTBEAT_INTERVAL:
                        active_state["heartbeat"] = now
                        emit_heartbeat = True
                        heartbeat_keys = set(active_state["keys"])
                        break
                    stream_key = _next_due(keys, active_state["keys"], pending, last_emit, now, min_interval)
                    if stream_key is not None:
                        msg, pending[stream_key] = pending[stream_key], None
                    if msg is None:
                        wake.wait(timeout=0.02)
            if sync_target is not None:
                sync_subscriptions(sync_target)
                continue
            if emit_heartbeat:
                with failure_lock:
                    failures_snapshot = dict(failures)
                _write_status(heartbeat_keys, emitted, failures_snapshot, preview=preview)
                continue
            if msg is None or stream_key is None:
                continue
            try:
                last_emit[stream_key] = time.monotonic()
                if projector and active_state["map_cloud"] and stream_key == "chest_front_d457_depth":
                    projector.observe("depth", msg)
                output = _encode_image(msg, stream_key,
                                       _profile_or_default(profiles, stream_key))
                if output is not None:
                    emitted[stream_key] += 1
                    if emitted[stream_key] == 1 or emitted[stream_key] % 300 == 0:
                        print(f"[relay] frame encoded key={stream_key} count={emitted[stream_key]} "
                              f"bytes={len(output.data)}", flush=True)
                    # rclpy publishers are safe to call from worker threads;
                    # publishing here avoids relying on a timer callback in
                    # the host Jazzy executor, which previously produced a
                    # first frame followed by a stalled output stream.
                    publishers[stream_key].publish(output)
                    if emitted[stream_key] == 1 or emitted[stream_key] % 300 == 0:
                        print(f"[relay] output published key={stream_key} count={emitted[stream_key]} "
                              f"bytes={len(output.data)}", flush=True)
            except Exception as exc:
                log_frame_failure(stream_key, exc)

    publishers = {}
    for key, topic in CAMERAS.items():
        output_topic = f"/agibot_a3/camera_{key}"
        pub = node.create_publisher(CompressedImage, output_topic, qos)
        publishers[key] = pub
        print(f"[relay] Jazzy input available key={key} topic={output_topic} domain=232", flush=True)
    sync_subscriptions(active_state["keys"])
    _write_status(active_state["keys"], emitted, failures, preview=preview)
    for worker_index in range(worker_count):
        threading.Thread(target=worker, args=(worker_index,), daemon=True,
                         name=f"a3-camera-encoder-{worker_index}").start()

    lidar_pub = node.create_publisher(UInt8MultiArray, "/agibot_a3/lidar_cloud", qos)
    def push_lidar(msg):
        try:
            if projector and active_state["map_cloud"]:
                projector.observe("lidar", msg)
            output = _encode_cloud(msg)
            if output is not None:
                lidar_pub.publish(output)
        except Exception as exc:
            print(f"[relay] input failed key=lidar_cloud: {type(exc).__name__}: {exc!r}", flush=True)
    node.create_subscription(PointCloud2, "/hal/neck_middle_livox_lidar/pointcloud",
                             push_lidar, qos, callback_group=group)
    print("[relay] Jazzy input ready key=lidar_cloud topic=/agibot_a3/lidar_cloud domain=232", flush=True)
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    # Not executor.spin(): subscriptions are created/destroyed here, between
    # steps, so no other thread touches them while the wait set is built.
    while rclpy.ok():
        _spin_once_tolerant(executor)
        with subscriptions_lock:
            target, sync_request[0] = sync_request[0], None
        if target is not None:
            _sync_camera_subscriptions(node, subscriptions, target, _make_subscription)


def _output_one(key, messages):
    # Keep the converted samples in the robot domain.  The existing isolated
    # A3 core bridge then forwards only these small frontend payloads to 42.
    os.environ["ROS_DOMAIN_ID"] = "232"
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2
    from std_msgs.msg import UInt8MultiArray
    from rclpy.serialization import deserialize_message
    rclpy.init()
    node = Node(f"a3_jazzy_media_relay_output_{key}")
    pubs = {}
    while rclpy.ok():
        try:
            _, payload = messages.get(timeout=0.05)
        except queue.Empty:
            rclpy.spin_once(node, timeout_sec=0.0)
            continue
        try:
            if key == "lidar_cloud":
                output = _encode_cloud(deserialize_message(payload, PointCloud2))
                msg_type = UInt8MultiArray
            else:
                output = _encode_image(deserialize_message(payload, Image), key)
                msg_type = CompressedImage
        except Exception as exc:
            print(f"[relay] encode failed key={key}: {exc}", flush=True)
            continue
        if output is None:
            continue
        topic = f"/agibot_a3/{'lidar_cloud' if key == 'lidar_cloud' else 'camera_' + key}"
        if topic not in pubs:
            pubs[topic] = node.create_publisher(msg_type, topic, 1)
            print(f"[relay] publisher created topic={topic}", flush=True)
        pubs[topic].publish(output)
        rclpy.spin_once(node, timeout_sec=0.0)


def _relay_localization(profile, servers, output_path):
    # 定位子进程使用独立解释器，启动 ROS 前幂等地初始化日志输出。
    if logsafe is not None:
        logsafe.install(check_fd=False)
    # The SLAM discovery network is separate from the media relay's DDS setup.
    os.environ["ROS_DOMAIN_ID"] = "232"
    os.environ["ROS_DISCOVERY_SERVER"] = servers
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["FASTDDS_DEFAULT_PROFILES_FILE"] = profile
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    path = Path(output_path)
    temporary = path.with_suffix(f".{os.getpid()}.tmp")
    last_write = 0.0

    def publish_sample(msg):
        nonlocal last_write
        received_at = time.monotonic()
        if received_at - last_write < 0.1:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        sample = [received_at, msg.header.frame_id, msg.header.stamp.sec,
                  msg.header.stamp.nanosec, p.x, p.y, q.x, q.y, q.z, q.w, msg.child_frame_id, p.z]
        temporary.write_text(json.dumps(sample), encoding="utf-8")
        temporary.replace(path)
        last_write = received_at

    rclpy.init()
    node = rclpy.create_node("a3_jazzy_localization_relay")
    node.create_subscription(Odometry, "/slam/localization/odometry",
                             publish_sample, qos_profile_sensor_data)
    print("[relay] Jazzy localization subscriber ready", flush=True)
    try:
        rclpy.spin(node)
    finally:
        temporary.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    _check_image_dependencies()
    profile = os.environ.get("A3_SLAM_DDS_PROFILE")
    servers = os.environ.get("A3_SLAM_DISCOVERY_SERVERS")
    localization = None
    if profile and servers and os.path.isfile(profile):
        output = "/opt/phanthy-motus/data/a3-relay/localization.json"
        Path(output).unlink(missing_ok=True)
        localization = mp.get_context("spawn").Process(
            target=_relay_localization, args=(profile, servers, output),
            name="a3-jazzy-localization-relay", daemon=True)
        localization.start()
    elif profile:
        print(f"[relay] localization DDS profile or discovery servers unavailable: {profile}", flush=True)
    if localization is None:
        _media_all()
        return

    def stop(_signal, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, stop)
    try:
        _media_all()
    finally:
        localization.terminate()
        localization.join(timeout=2)


if __name__ == "__main__":
    main()
