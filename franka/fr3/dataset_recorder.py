"""Read-only synchronized multimodal episode recorder for Franka FR3 (LeRobot format)."""

from __future__ import annotations

import copy
import json
import logging
import math
import os
from pathlib import Path
import re
import threading
import time

import numpy as np

from common.vendor_runtime import action_schema, tool
try:
    from hardware import canonical_ip
except ImportError:
    from franka.fr3.hardware import canonical_ip

log = logging.getLogger(__name__)

VALID_ARMS = ("left", "right")
DATASET_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
CAMERA_KEY_RE = re.compile(r"[^A-Za-z0-9_]+")
DEFAULT_FPS = 20.0
MIN_FPS = 1.0
MAX_FPS = 60.0
MAX_TASK_BYTES = 512
CHUNK_SIZE = 1000
STALE_FRAME_MS = 1000.0


def _sanitize_camera_key(label: str) -> str:
    cleaned = CAMERA_KEY_RE.sub("_", label.strip("/")).strip("_")
    return cleaned or "camera"


def _validate_dataset_name(name) -> str:
    if not isinstance(name, str) or not DATASET_NAME_RE.fullmatch(name):
        raise ValueError(
            "dataset_name must be 1-64 characters matching [A-Za-z0-9_.-] "
            "and start with an alphanumeric character"
        )
    if name in (".", "..") or ".." in name:
        raise ValueError("dataset_name must not contain path traversal segments")
    return name


def _validate_task(task) -> str:
    if not isinstance(task, str) or not task.strip():
        raise ValueError("task must be a non-empty string")
    text = task.strip()
    if len(text.encode("utf-8")) > MAX_TASK_BYTES:
        raise ValueError(f"task must be at most {MAX_TASK_BYTES} UTF-8 bytes")
    return text


def _validate_fps(fps) -> float:
    if fps is None:
        return DEFAULT_FPS
    if isinstance(fps, bool) or not isinstance(fps, (int, float)) or not math.isfinite(fps):
        raise ValueError("fps must be a finite number")
    value = float(fps)
    if not MIN_FPS <= value <= MAX_FPS:
        raise ValueError(f"fps must be between {MIN_FPS:g} and {MAX_FPS:g}")
    return value


def _default_output_root() -> Path:
    configured = os.environ.get("FRANKA_DATASET_DIR", "").strip()
    if configured:
        return Path(configured).expanduser().resolve()
    return (Path.home() / "lerobot_datasets").resolve()


def _resolve_output_root(output_dir=None) -> Path:
    if output_dir is None or (isinstance(output_dir, str) and not output_dir.strip()):
        return _default_output_root()
    if not isinstance(output_dir, str):
        raise ValueError("output_dir must be a directory path string")
    return Path(output_dir.strip()).expanduser().resolve()


class _RosImageSubscriber:
    """Subscribe to one or more ROS 2 CompressedImage topics without owning hardware."""

    def __init__(self, ros2, topics: dict[str, str]):
        self._ros2 = ros2
        self._topics = dict(topics)
        self._lock = threading.Lock()
        self._latest: dict[str, dict] = {}
        self._stop = threading.Event()
        self._node = None
        self._thread = None
        if not self._topics:
            return
        if ros2 is None:
            raise RuntimeError("ROS 2 context is required to subscribe to camera topics")
        self._start()

    def _start(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        node_name = f"franka_dataset_recorder_{int(time.monotonic_ns() % 1_000_000_000)}"
        self._node = Node(node_name, context=self._ros2.ctx_core)
        try:
            for cam_key, topic in self._topics.items():
                self._node.create_subscription(
                    CompressedImage,
                    topic,
                    lambda msg, key=cam_key: self._on_frame(key, msg),
                    qos,
                )
            self._thread = threading.Thread(
                target=self._spin,
                args=(rclpy,),
                name="fr3-dataset-cam-sub",
                daemon=True,
            )
            self._thread.start()
        except Exception:
            self._node.destroy_node()
            self._node = None
            raise

    def _spin(self, rclpy):
        while not self._stop.is_set() and self._node is not None:
            try:
                rclpy.spin_once(self._node, timeout_sec=0.05)
            except Exception as exc:
                log.warning("[dataset_recorder] camera spin error: %s", exc)
                time.sleep(0.05)

    def _on_frame(self, cam_key: str, msg):
        now_ms = time.time() * 1000.0
        stamp_ms = now_ms
        try:
            sec = getattr(msg.header.stamp, "sec", 0)
            nanosec = getattr(msg.header.stamp, "nanosec", 0)
            if sec or nanosec:
                stamp_ms = sec * 1000.0 + nanosec * 1e-6
        except Exception:
            pass
        data = bytes(msg.data)
        with self._lock:
            self._latest[cam_key] = {
                "data": data,
                "format": getattr(msg, "format", "jpeg") or "jpeg",
                "timestamp_ms": stamp_ms,
                "received_ms": now_ms,
            }

    def snapshot(self) -> dict[str, dict]:
        with self._lock:
            return {key: dict(val) for key, val in self._latest.items()}

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        node, self._node = self._node, None
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass


def _decode_jpeg(data: bytes):
    try:
        import cv2
    except ImportError:
        return None
    arr = np.frombuffer(data, dtype=np.uint8)
    if arr.size == 0:
        return None
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)


def _write_video_or_frames(
    dataset_root: Path,
    cam_key: str,
    episode_index: int,
    frames: list[bytes | None],
    fps: float,
) -> dict:
    """Encode RGB frames to MP4 via OpenCV; fall back to JPEG frames if unavailable."""
    chunk = episode_index // CHUNK_SIZE
    video_dir = dataset_root / "videos" / f"chunk-{chunk:03d}" / f"observation.images.{cam_key}"
    video_dir.mkdir(parents=True, exist_ok=True)
    valid_bytes = [frame for frame in frames if frame]
    if not valid_bytes:
        return {"kind": "empty", "path": None, "frames_written": 0, "shape": None}

    decoded_first = _decode_jpeg(valid_bytes[0])
    if decoded_first is not None:
        try:
            import cv2

            height, width = decoded_first.shape[:2]
            video_path = video_dir / f"episode_{episode_index:06d}.mp4"
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(str(video_path), fourcc, float(fps), (width, height))
            if writer.isOpened():
                last_img = decoded_first
                written = 0
                try:
                    for raw in frames:
                        img = _decode_jpeg(raw) if raw else None
                        if img is None:
                            img = last_img
                        elif img.shape[:2] != (height, width):
                            img = cv2.resize(img, (width, height))
                        last_img = img
                        writer.write(img)
                        written += 1
                finally:
                    writer.release()
                if video_path.exists() and video_path.stat().st_size > 0:
                    return {
                        "kind": "mp4",
                        "path": str(video_path.relative_to(dataset_root).as_posix()),
                        "frames_written": written,
                        "shape": [height, width, 3],
                    }
        except Exception as exc:
            log.warning("[dataset_recorder] MP4 encoding fell back to JPEG frames: %s", exc)

    frame_dir = video_dir / f"episode_{episode_index:06d}"
    frame_dir.mkdir(parents=True, exist_ok=True)
    last_raw = valid_bytes[0]
    written = 0
    for idx, raw in enumerate(frames):
        payload = raw if raw else last_raw
        last_raw = payload
        (frame_dir / f"frame_{idx:06d}.jpg").write_bytes(payload)
        written += 1
    return {
        "kind": "jpeg_frames",
        "path": str(frame_dir.relative_to(dataset_root).as_posix()),
        "frames_written": written,
        "shape": None,
    }


def _write_episode_table(
    dataset_root: Path,
    episode_index: int,
    rows: list[dict],
) -> tuple[str, str]:
    """Write LeRobot episode rows to Parquet when pyarrow exists, else JSONL."""
    chunk = episode_index // CHUNK_SIZE
    data_dir = dataset_root / "data" / f"chunk-{chunk:03d}"
    data_dir.mkdir(parents=True, exist_ok=True)
    try:
        import pyarrow as pa
        import pyarrow.parquet as pq

        parquet_path = data_dir / f"episode_{episode_index:06d}.parquet"
        table = pa.Table.from_pylist(rows)
        pq.write_table(table, parquet_path)
        return "parquet", str(parquet_path.relative_to(dataset_root).as_posix())
    except ImportError:
        pass

    jsonl_path = data_dir / f"episode_{episode_index:06d}.jsonl"
    with jsonl_path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
    return "jsonl", str(jsonl_path.relative_to(dataset_root).as_posix())


def _vector_stats(vectors: list[list[float]]) -> dict:
    arr = np.asarray(vectors, dtype=np.float64)
    return {
        "min": arr.min(axis=0).tolist(),
        "max": arr.max(axis=0).tolist(),
        "mean": arr.mean(axis=0).tolist(),
        "std": arr.std(axis=0).tolist(),
        "count": [int(arr.shape[0])],
    }


class DatasetRecorderPlugin:
    """Read-only multimodal LeRobot episode recorder for Franka FR3."""

    PREFIX = "dataset_recorder"

    def __init__(
        self,
        config,
        namespace="franka",
        ros2=None,
        *,
        arm_manager=None,
        gripper_manager=None,
        sensor_plugin=None,
        camera_plugin=None,
        controller_configuration=None,
        frame_subscriber_factory=None,
        output_root=None,
    ):
        self._config = dict(config or {})
        self._namespace = (namespace or "franka").strip("/") or "franka"
        self._ros2 = ros2
        self._arm_manager = arm_manager
        self._gripper_manager = gripper_manager
        self._sensor_plugin = sensor_plugin
        self._camera_plugin = camera_plugin
        self._controller_configuration = controller_configuration
        self._frame_subscriber_factory = frame_subscriber_factory or (
            lambda topics: _RosImageSubscriber(self._ros2, topics)
        )
        self._default_root = (
            Path(output_root).expanduser().resolve()
            if output_root is not None
            else _default_output_root()
        )
        self._lock = threading.RLock()
        self._closed = False
        self._state = "idle"
        self._dataset = None
        self._subscriber = None
        self._record_stop = None
        self._record_thread = None
        self._buffer: list[dict] = []
        self._episode_started_mono = 0.0
        self._episode_stats = self._empty_episode_stats()

    @staticmethod
    def _empty_episode_stats() -> dict:
        return {
            "frames": 0,
            "dropped_ticks": 0,
            "missing_state_frames": 0,
            "missing_camera_frames": 0,
            "max_sync_skew_ms": 0.0,
        }

    def start(self):
        pass

    def stop(self):
        with self._lock:
            self._closed = True
            self._stop_recording_thread_locked()
            self._close_subscriber_locked()
            self._buffer = []
            self._state = "idle"

    def get_tools(self):
        schema = action_schema(
            {
                "create_dataset": (
                    ["dataset_name", "task", "fps", "arms", "robot_ips", "cameras", "output_dir"],
                    "Initialize a LeRobot dataset session in ready state without interrupting teleoperation.",
                ),
                "start_episode": (
                    [],
                    "Begin synchronized recording of the next episode from active FR3 state, gripper and cameras.",
                ),
                "save_episode": (
                    [],
                    "Stop recording the current episode, persist it to disk, and return to ready state for environment reset.",
                ),
                "discard_episode": (
                    [],
                    "Stop recording and discard the current episode buffer without incrementing the episode index.",
                ),
                "finalize_dataset": (
                    [],
                    "Write LeRobot metadata (info.json, tasks.jsonl, episodes_stats.jsonl) and close the dataset session.",
                ),
                "status": (
                    [],
                    "Read recorder state, saved episode count, and live synchronization/drop metrics.",
                ),
                "list_datasets": (
                    ["output_dir"],
                    "List recorded datasets under the dataset output directory.",
                ),
            },
            {
                "dataset_name": {
                    "type": "string",
                    "description": "Dataset folder name (alphanumeric, '.', '_', '-').",
                },
                "task": {
                    "type": "string",
                    "description": "Natural-language task instruction stored in LeRobot tasks.jsonl.",
                },
                "fps": {
                    "type": "number",
                    "default": DEFAULT_FPS,
                    "minimum": MIN_FPS,
                    "maximum": MAX_FPS,
                    "description": "Target synchronized sampling rate in Hz (1-60).",
                },
                "arms": {
                    "type": "array",
                    "items": {"type": "string", "enum": list(VALID_ARMS)},
                    "description": "Optional FR3 arms to record (left and/or right) when controller configuration is active.",
                },
                "robot_ips": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Optional explicit FR3 IP list for standalone mode without controller configuration.",
                },
                "cameras": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Optional camera ROS topics or ext_camera instance IDs; defaults to active RGB cameras.",
                },
                "output_dir": {
                    "type": "string",
                    "description": "Optional base directory for storing LeRobot datasets.",
                },
            },
        )
        return [
            tool(
                self.PREFIX,
                "actuator",
                "Read-only FR3 multimodal episode recorder (joints, gripper, RealSense RGB) exporting LeRobot datasets with continuous save/discard/reset workflow.",
                schema,
            )
        ]

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        handlers = {
            "create_dataset": self._create_dataset,
            "start_episode": self._start_episode,
            "save_episode": self._save_episode,
            "discard_episode": self._discard_episode,
            "finalize_dataset": self._finalize_dataset,
            "status": self._status,
            "list_datasets": self._list_datasets,
        }
        handler = handlers.get(action)
        if handler is None:
            return None
        return handler(args)

    def _resolve_arms(self, args) -> list[tuple[str, str]]:
        """Resolve (label, robot_ip) pairs without opening exclusive FCI control."""
        if args.get("robot_ips"):
            raw_ips = args["robot_ips"]
            if not isinstance(raw_ips, list) or not raw_ips:
                raise ValueError("robot_ips must be a non-empty list of IP addresses")
            resolved = []
            seen = set()
            for idx, raw in enumerate(raw_ips):
                ip = canonical_ip(raw)
                if ip in seen:
                    continue
                seen.add(ip)
                resolved.append((f"arm{idx}", ip))
            return resolved

        requested_arms = args.get("arms")
        if requested_arms is not None:
            if (
                not isinstance(requested_arms, list)
                or not requested_arms
                or any(a not in VALID_ARMS for a in requested_arms)
            ):
                raise ValueError("arms must be a non-empty subset of ['left', 'right']")
            requested_arms = list(dict.fromkeys(requested_arms))

        if self._controller_configuration is not None:
            snap = self._controller_configuration.snapshot()
            arm_ips = snap[1] if isinstance(snap, tuple) and len(snap) >= 2 else {}
            if isinstance(arm_ips, dict) and arm_ips:
                chosen = requested_arms or [a for a in VALID_ARMS if a in arm_ips]
                missing = [a for a in chosen if a not in arm_ips]
                if missing:
                    raise ValueError(f"Configured controller has no IP for arm(s): {', '.join(missing)}")
                return [(arm, canonical_ip(arm_ips[arm])) for arm in chosen]

        # Fall back to config.yaml motion_arm_ips or active sensor_plugin instances.
        cfg_ips = self._config.get("motion_arm_ips") or {}
        if isinstance(cfg_ips, dict) and cfg_ips:
            chosen = requested_arms or [a for a in VALID_ARMS if a in cfg_ips]
            pairs = [(arm, canonical_ip(cfg_ips[arm])) for arm in chosen if arm in cfg_ips]
            if pairs:
                return pairs

        if self._sensor_plugin is not None:
            discovered = []
            seen = set()
            with self._sensor_plugin._lock:
                for inst in self._sensor_plugin._instances.values():
                    ip = (inst.config or {}).get("robot_ip")
                    if not ip and getattr(inst, "session", None) is not None:
                        ip = getattr(inst.session, "address", None)
                    if ip and ip not in seen:
                        seen.add(ip)
                        label = (inst.config or {}).get("arm") or f"arm{len(discovered)}"
                        discovered.append((label, canonical_ip(ip)))
            if discovered:
                return discovered

        raise ValueError(
            "No FR3 arm IPs available; provide robot_ips, configure controller_configuration, "
            "or start a joint_states card first"
        )

    def _resolve_cameras(self, args) -> dict[str, str]:
        """Resolve {camera_key: ros_topic} from explicit args, input_topics, or active ext_camera cards."""
        requested = args.get("cameras")
        if requested is not None and not isinstance(requested, list):
            raise ValueError("cameras must be a list of topic strings or ext_camera instance IDs")

        active_views = {}
        if self._camera_plugin is not None:
            with self._camera_plugin._lock:
                for inst_id in list(self._camera_plugin._nodes):
                    info = self._camera_plugin._info(inst_id)
                    topic = (info.get("topic_out") or [{}])[0].get("topic", "")
                    if topic:
                        active_views[inst_id] = (topic, info.get("channel", "rgb"))

        topics: dict[str, str] = {}
        if requested:
            for item in requested:
                if not isinstance(item, str) or not item.strip():
                    raise ValueError("Each camera entry must be a non-empty string")
                entry = item.strip()
                if entry.startswith("/"):
                    topics[_sanitize_camera_key(entry)] = entry
                elif entry in active_views:
                    topics[_sanitize_camera_key(entry)] = active_views[entry][0]
                else:
                    raise ValueError(f"Camera '{entry}' is not an active ext_camera instance or ROS topic")
            return topics

        # Check canvas input_topics if wired.
        input_topics = args.get("input_topics") or []
        if isinstance(input_topics, list):
            for topic in input_topics:
                if isinstance(topic, str) and topic.startswith("/") and topic.endswith("/rgb"):
                    topics[_sanitize_camera_key(topic)] = topic
            if topics:
                return topics

        # Default: attach all currently active RGB ext_camera instances.
        for inst_id, (topic, channel) in sorted(active_views.items()):
            if channel == "rgb":
                topics[_sanitize_camera_key(inst_id)] = topic
        return topics

    def _read_arm_state(self, label: str, ip: str) -> dict:
        """Read-only state lookup: prefer active local FCI session, else active PNP stream."""
        if self._arm_manager is not None:
            snap = self._arm_manager.read_active_state(ip)
            if snap and snap.get("connected") and len(snap.get("q", [])) == 7:
                return snap
        if self._sensor_plugin is not None:
            with self._sensor_plugin._lock:
                instances = list(self._sensor_plugin._instances.values())
            for inst in instances:
                sess = getattr(inst, "session", None)
                if sess is None:
                    continue
                if getattr(sess, "address", None) == ip or (inst.config or {}).get("arm") == label:
                    snap = sess.snapshot()
                    if snap and snap.get("connected") and len(snap.get("q", [])) == 7:
                        return snap
        return {}

    def _read_gripper_state(self, ip: str) -> dict:
        if self._gripper_manager is not None:
            snap = self._gripper_manager.read_active_state(ip)
            if snap and snap.get("connected"):
                return snap
        return {}

    def _close_subscriber_locked(self):
        sub, self._subscriber = self._subscriber, None
        if sub is not None:
            try:
                sub.close()
            except Exception as exc:
                log.warning("[dataset_recorder] failed closing camera subscriber: %s", exc)

    def _stop_recording_thread_locked(self):
        stop_event, self._record_stop = self._record_stop, None
        thread, self._record_thread = self._record_thread, None
        if stop_event is not None:
            stop_event.set()
        if thread is not None and thread.is_alive():
            self._lock.release()
            try:
                thread.join(timeout=2.0)
            finally:
                self._lock.acquire()

    def _create_dataset(self, args) -> dict:
        with self._lock:
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            if self._state != "idle":
                raise RuntimeError(
                    f"Cannot create dataset while recorder is '{self._state}'; "
                    "finalize_dataset first"
                )
            name = _validate_dataset_name(args.get("dataset_name"))
            task = _validate_task(args.get("task"))
            fps = _validate_fps(args.get("fps"))
            arms = self._resolve_arms(args)
            cameras = self._resolve_cameras(args)
            root = (
                _resolve_output_root(args.get("output_dir"))
                if args.get("output_dir")
                else self._default_root
            )
            dataset_path = (root / name).resolve()
            if dataset_path.parent != root:
                raise ValueError("dataset_name resolves outside output_dir")
            if dataset_path.exists() and any(dataset_path.iterdir()):
                raise ValueError(f"Dataset directory already exists and is not empty: {dataset_path}")

            subscriber = self._frame_subscriber_factory(cameras) if cameras else None
            try:
                (dataset_path / "meta").mkdir(parents=True, exist_ok=True)
                (dataset_path / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
            except Exception:
                if subscriber is not None:
                    subscriber.close()
                raise

            self._subscriber = subscriber
            self._dataset = {
                "name": name,
                "task": task,
                "fps": fps,
                "arms": arms,
                "cameras": cameras,
                "path": dataset_path,
                "episodes": [],
                "episode_stats": [],
                "total_frames": 0,
                "data_format": "jsonl",
                "video_shapes": {},
                "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            }
            self._buffer = []
            self._episode_stats = self._empty_episode_stats()
            self._state = "ready"
            return self._status_locked()

    def _start_episode(self, _args) -> dict:
        with self._lock:
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            if self._state != "ready" or self._dataset is None:
                raise RuntimeError(
                    f"Cannot start_episode in state '{self._state}'; call create_dataset first"
                )
            self._buffer = []
            self._episode_stats = self._empty_episode_stats()
            self._episode_started_mono = time.monotonic()
            stop_event = threading.Event()
            self._record_stop = stop_event
            self._state = "recording"
            thread = threading.Thread(
                target=self._record_loop,
                args=(stop_event, self._dataset["fps"], list(self._dataset["arms"]), dict(self._dataset["cameras"])),
                name="fr3-episode-recorder",
                daemon=True,
            )
            self._record_thread = thread
            thread.start()
            return self._status_locked()

    def _sample_once(self, arms: list[tuple[str, str]], cameras: dict[str, str], frame_index: int, rel_t: float) -> dict:
        now_ms = time.time() * 1000.0
        state_vec: list[float] = []
        action_vec: list[float] = []
        state_stamps: list[float] = []
        missing_state = False

        for label, ip in arms:
            arm_snap = self._read_arm_state(label, ip)
            q = arm_snap.get("q")
            if isinstance(q, list) and len(q) == 7 and all(math.isfinite(v) for v in q):
                state_vec.extend(float(v) for v in q)
                q_d = arm_snap.get("q_d")
                if isinstance(q_d, list) and len(q_d) == 7 and all(math.isfinite(v) for v in q_d):
                    action_vec.extend(float(v) for v in q_d)
                else:
                    action_vec.extend(float(v) for v in q)
                ts = arm_snap.get("timestamp_ms")
                if isinstance(ts, (int, float)) and math.isfinite(ts):
                    state_stamps.append(float(ts))
            else:
                missing_state = True
                state_vec.extend([0.0] * 7)
                action_vec.extend([0.0] * 7)

            grip_snap = self._read_gripper_state(ip)
            width = grip_snap.get("width")
            if isinstance(width, (int, float)) and math.isfinite(width):
                state_vec.append(float(width))
                action_vec.append(float(width))
            else:
                state_vec.append(0.0)
                action_vec.append(0.0)

        cam_frames: dict[str, bytes | None] = {}
        cam_stamps: list[float] = []
        missing_cam = False
        cam_snaps = self._subscriber.snapshot() if self._subscriber is not None else {}
        for cam_key in cameras:
            item = cam_snaps.get(cam_key)
            if item and item.get("data"):
                cam_frames[cam_key] = item["data"]
                ts = item.get("timestamp_ms", now_ms)
                cam_stamps.append(float(ts))
            else:
                cam_frames[cam_key] = None
                missing_cam = True

        skew_ms = 0.0
        if state_stamps and cam_stamps:
            skew_ms = max(abs(s - c) for s in state_stamps for c in cam_stamps)
        elif len(cam_stamps) >= 2:
            skew_ms = max(cam_stamps) - min(cam_stamps)

        return {
            "frame_index": frame_index,
            "timestamp": round(rel_t, 6),
            "wall_timestamp_ms": round(now_ms, 3),
            "observation.state": state_vec,
            "action": action_vec,
            "cameras": cam_frames,
            "missing_state": missing_state,
            "missing_cam": missing_cam,
            "sync_skew_ms": skew_ms,
        }

    def _record_loop(self, stop_event: threading.Event, fps: float, arms, cameras):
        period = 1.0 / fps
        t0 = time.monotonic()
        next_tick = t0
        frame_idx = 0
        while not stop_event.is_set():
            now = time.monotonic()
            sample = self._sample_once(arms, cameras, frame_idx, now - t0)
            with self._lock:
                if self._state != "recording":
                    break
                self._buffer.append(sample)
                self._episode_stats["frames"] += 1
                if sample["missing_state"]:
                    self._episode_stats["missing_state_frames"] += 1
                if sample["missing_cam"]:
                    self._episode_stats["missing_camera_frames"] += 1
                if sample["sync_skew_ms"] > self._episode_stats["max_sync_skew_ms"]:
                    self._episode_stats["max_sync_skew_ms"] = round(sample["sync_skew_ms"], 3)
            frame_idx += 1
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay < -0.5 * period:
                skipped = int(abs(delay) // period)
                with self._lock:
                    self._episode_stats["dropped_ticks"] += max(1, skipped)
                next_tick = time.monotonic()
            elif delay > 0:
                stop_event.wait(delay)

    def _save_episode(self, _args) -> dict:
        with self._lock:
            if self._state != "recording" or self._dataset is None:
                raise RuntimeError(
                    f"Cannot save_episode in state '{self._state}'; call start_episode first"
                )
            self._stop_recording_thread_locked()
            samples = self._buffer
            stats = dict(self._episode_stats)
            duration_s = max(0.0, time.monotonic() - self._episode_started_mono)
            self._buffer = []
            self._episode_stats = self._empty_episode_stats()
            self._state = "ready"

            if not samples:
                raise RuntimeError("No frames were captured for this episode; nothing saved")

            ds = self._dataset
            episode_index = len(ds["episodes"])
            global_index_start = ds["total_frames"]
            rows = []
            for offset, sample in enumerate(samples):
                rows.append(
                    {
                        "observation.state": sample["observation.state"],
                        "action": sample["action"],
                        "timestamp": sample["timestamp"],
                        "frame_index": offset,
                        "episode_index": episode_index,
                        "index": global_index_start + offset,
                        "task_index": 0,
                    }
                )

            data_format, data_relpath = _write_episode_table(ds["path"], episode_index, rows)
            ds["data_format"] = data_format

            videos = {}
            for cam_key in ds["cameras"]:
                cam_bytes = [sample["cameras"].get(cam_key) for sample in samples]
                video_info = _write_video_or_frames(
                    ds["path"], cam_key, episode_index, cam_bytes, ds["fps"]
                )
                videos[cam_key] = video_info
                if video_info.get("shape"):
                    ds["video_shapes"][cam_key] = video_info["shape"]

            ep_meta = {
                "episode_index": episode_index,
                "tasks": [ds["task"]],
                "length": len(rows),
                "data_path": data_relpath,
                "videos": videos,
                "actual_fps": round(len(rows) / duration_s, 2) if duration_s > 0 else ds["fps"],
                "max_sync_skew_ms": stats["max_sync_skew_ms"],
                "dropped_ticks": stats["dropped_ticks"],
                "missing_state_frames": stats["missing_state_frames"],
                "missing_camera_frames": stats["missing_camera_frames"],
            }
            ds["episodes"].append(ep_meta)
            ds["total_frames"] += len(rows)

            ep_stats = {
                "episode_index": episode_index,
                "stats": {
                    "observation.state": _vector_stats([r["observation.state"] for r in rows]),
                    "action": _vector_stats([r["action"] for r in rows]),
                },
            }
            ds["episode_stats"].append(ep_stats)

            # Persist episodes.jsonl incrementally so saved episodes survive crashes.
            with (ds["path"] / "meta" / "episodes.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(ep_meta, allow_nan=False, separators=(",", ":")) + "\n")

            return {
                **self._status_locked(),
                "saved_episode": ep_meta,
            }

    def _discard_episode(self, _args) -> dict:
        with self._lock:
            if self._state != "recording" or self._dataset is None:
                raise RuntimeError(
                    f"Cannot discard_episode in state '{self._state}'; no active episode recording"
                )
            self._stop_recording_thread_locked()
            discarded_frames = len(self._buffer)
            self._buffer = []
            self._episode_stats = self._empty_episode_stats()
            self._state = "ready"
            return {
                **self._status_locked(),
                "discarded_frames": discarded_frames,
            }

    def _finalize_dataset(self, _args) -> dict:
        with self._lock:
            if self._state == "recording":
                raise RuntimeError(
                    "An episode is still recording; call save_episode or discard_episode before finalize_dataset"
                )
            if self._state != "ready" or self._dataset is None:
                raise RuntimeError("No active dataset to finalize")

            ds = self._dataset
            state_names = []
            for label, _ip in ds["arms"]:
                state_names.extend([f"{label}_joint{i}" for i in range(1, 8)])
                state_names.append(f"{label}_gripper_width_m")

            features = {
                "observation.state": {
                    "dtype": "float32",
                    "shape": [len(state_names)],
                    "names": state_names,
                },
                "action": {
                    "dtype": "float32",
                    "shape": [len(state_names)],
                    "names": state_names,
                },
                "timestamp": {"dtype": "float32", "shape": [1]},
                "frame_index": {"dtype": "int64", "shape": [1]},
                "episode_index": {"dtype": "int64", "shape": [1]},
                "index": {"dtype": "int64", "shape": [1]},
                "task_index": {"dtype": "int64", "shape": [1]},
            }
            for cam_key in ds["cameras"]:
                features[f"observation.images.{cam_key}"] = {
                    "dtype": "video",
                    "shape": ds["video_shapes"].get(cam_key) or [480, 640, 3],
                    "names": ["height", "width", "channel"],
                }

            ext = "parquet" if ds["data_format"] == "parquet" else "jsonl"
            info = {
                "codebase_version": "v2.1",
                "robot_type": "franka_fr3",
                "fps": ds["fps"],
                "total_episodes": len(ds["episodes"]),
                "total_frames": ds["total_frames"],
                "total_tasks": 1,
                "total_videos": len(ds["episodes"]) * len(ds["cameras"]),
                "total_chunks": max(1, math.ceil(max(1, len(ds["episodes"])) / CHUNK_SIZE)),
                "chunks_size": CHUNK_SIZE,
                "data_format": ds["data_format"],
                "data_path": f"data/chunk-{{episode_chunk:03d}}/episode_{{episode_index:06d}}.{ext}",
                "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
                "arms": [{"label": label, "robot_ip": ip} for label, ip in ds["arms"]],
                "cameras": dict(ds["cameras"]),
                "created_at": ds["created_at"],
                "finalized_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "features": features,
            }

            meta_dir = ds["path"] / "meta"
            (meta_dir / "info.json").write_text(
                json.dumps(info, indent=2, allow_nan=False) + "\n", encoding="utf-8"
            )
            (meta_dir / "tasks.jsonl").write_text(
                json.dumps({"task_index": 0, "task": ds["task"]}, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            with (meta_dir / "episodes_stats.jsonl").open("w", encoding="utf-8") as handle:
                for item in ds["episode_stats"]:
                    handle.write(json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n")

            summary = {
                "dataset_name": ds["name"],
                "dataset_path": str(ds["path"]),
                "task": ds["task"],
                "fps": ds["fps"],
                "total_episodes": len(ds["episodes"]),
                "total_frames": ds["total_frames"],
                "data_format": ds["data_format"],
            }
            self._close_subscriber_locked()
            self._dataset = None
            self._buffer = []
            self._episode_stats = self._empty_episode_stats()
            self._state = "idle"
            return {
                **self._status_locked(),
                "finalized": summary,
            }

    def _status(self, _args) -> dict:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> dict:
        result = {
            "state": self._state,
            "read_only_robot": True,
            "dataset": None,
            "current_episode": None,
        }
        if self._dataset is not None:
            ds = self._dataset
            result["dataset"] = {
                "name": ds["name"],
                "path": str(ds["path"]),
                "task": ds["task"],
                "fps": ds["fps"],
                "arms": [{"label": label, "robot_ip": ip} for label, ip in ds["arms"]],
                "cameras": dict(ds["cameras"]),
                "episodes_saved": len(ds["episodes"]),
                "total_frames": ds["total_frames"],
            }
        if self._state == "recording":
            elapsed = max(0.0, time.monotonic() - self._episode_started_mono)
            frames = self._episode_stats["frames"]
            result["current_episode"] = {
                "episode_index": len(self._dataset["episodes"]) if self._dataset else 0,
                "elapsed_s": round(elapsed, 3),
                "actual_fps": round(frames / elapsed, 2) if elapsed > 0 else 0.0,
                **self._episode_stats,
            }
        return result

    def _list_datasets(self, args) -> dict:
        root = (
            _resolve_output_root(args.get("output_dir"))
            if args.get("output_dir")
            else self._default_root
        )
        items = []
        if root.is_dir():
            for entry in sorted(root.iterdir()):
                if not entry.is_dir():
                    continue
                info_file = entry / "meta" / "info.json"
                if info_file.is_file():
                    try:
                        info = json.loads(info_file.read_text(encoding="utf-8"))
                        items.append(
                            {
                                "name": entry.name,
                                "path": str(entry),
                                "robot_type": info.get("robot_type"),
                                "fps": info.get("fps"),
                                "total_episodes": info.get("total_episodes", 0),
                                "total_frames": info.get("total_frames", 0),
                                "data_format": info.get("data_format"),
                            }
                        )
                    except Exception:
                        continue
        return {"output_dir": str(root), "datasets": items}
