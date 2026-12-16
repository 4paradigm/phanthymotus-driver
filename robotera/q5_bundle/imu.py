"""Read-only Q5 RealSense camera IMU card.

Primary source: ROS 2 `/camera/camera/accel/sample` and `/camera/camera/gyro/sample`
via `Q5SdkClient.sensor_snapshot("imu")`, keeping per-vector frame_id, timestamps,
and freshness strictly independent.

Fallback source: On Q5's internal NUC developer container `/sys` is mounted
read-only, so `realsense2_camera`'s buffered IIO trigger fails with
`Read-only file system`. When no fresh ROS 2 IMU frames arrive, an optional
read-only SSH stream reads the kernel HID-IIO `accel_3d` and `gyro_3d` sysfs
attributes directly without modifying `/sys` or restarting the camera.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import threading
import time

from q5_sdk_client import STALE_THRESHOLD_MS
from sensor_contract import topic_out

try:
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    _HAS_ROS2 = True
    _QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.VOLATILE)
except Exception:
    _HAS_ROS2 = False

CARD = "imu"
TYPE = "sensor"
TOPIC = "/{ns}/q5/imu"
FMT = "data/json"
HZ = 10.0
NODE = "q5_imu"
ROS_SOURCE_TOPICS = {
    "linear_acceleration": "/camera/camera/accel/sample",
    "angular_velocity": "/camera/camera/gyro/sample",
}
IIO_SOURCE_TOPICS = {
    "linear_acceleration": "sysfs:/sys/bus/iio/devices/accel_3d",
    "angular_velocity": "sysfs:/sys/bus/iio/devices/gyro_3d",
}
DESC = "Q5 相机 IMU：RealSense 线加速度与角速度实时数据（10 Hz，只读，无姿态输出）"
# Generous physical sanity bounds well above D455 full-scale (±16 g, ±2000 deg/s).
_MAX_ACCEL_M_S2 = 500.0
_MAX_GYRO_RAD_S = 100.0
_DEFAULT_KNOWN_HOSTS = Path(__file__).with_name("resource") / "ssh_known_hosts"

# Executed on Q5 NUC developer container (read-only sysfs polling, ~14 ms/sample).
_REMOTE_IIO_READER = r"""
import json, sys, time
from pathlib import Path

rate = max(1.0, min(50.0, float(sys.argv[1])))
period = 1.0 / rate
root = Path("/sys/bus/iio/devices")

def find_devices():
    found = {}
    for dev in sorted(root.glob("iio:device*")):
        name_file = dev / "name"
        if name_file.is_file():
            found[name_file.read_text().strip()] = dev
    return found.get("accel_3d"), found.get("gyro_3d")

def read_float(path, default=0.0):
    return float(path.read_text().strip()) if path.is_file() else default

def read_vec(dev, prefix):
    scale = read_float(dev / f"{prefix}_scale", 1.0)
    offset = read_float(dev / f"{prefix}_offset", 0.0)
    return [(int((dev / f"{prefix}_{axis}_raw").read_text().strip()) + offset) * scale
            for axis in ("x", "y", "z")]

accel_dev, gyro_dev = find_devices()
if accel_dev is None and gyro_dev is None:
    sys.exit(2)

while True:
    t0 = time.monotonic()
    payload = {"ts_ms": int(time.time() * 1000)}
    if accel_dev is not None:
        try:
            payload["accel"] = read_vec(accel_dev, "in_accel")
            payload["accel_frame_id"] = f"{accel_dev.name}:accel_3d"
        except (OSError, ValueError):
            pass
    if gyro_dev is not None:
        try:
            payload["gyro"] = read_vec(gyro_dev, "in_anglvel")
            payload["gyro_frame_id"] = f"{gyro_dev.name}:gyro_3d"
        except (OSError, ValueError):
            pass
    if "accel" in payload or "gyro" in payload:
        sys.stdout.write(json.dumps(payload) + "\n")
        sys.stdout.flush()
    sleep_s = period - (time.monotonic() - t0)
    if sleep_s > 0:
        time.sleep(sleep_s)
""".strip()


def _finite_float(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _vec3(raw):
    if isinstance(raw, dict):
        axes = (_finite_float(raw.get("x")), _finite_float(raw.get("y")), _finite_float(raw.get("z")))
    elif isinstance(raw, (list, tuple)) and len(raw) == 3:
        axes = tuple(_finite_float(item) for item in raw)
    else:
        return None
    return list(axes) if all(item is not None for item in axes) else None


def _clean_frame_id(raw):
    return raw if isinstance(raw, str) and raw else None


def _normalize_stream(stream: dict | None, default_topic: str) -> tuple[dict, list[float] | None]:
    stream = stream if isinstance(stream, dict) else {}
    raw_vec = _vec3(stream.get("value"))
    available = bool(stream.get("available", False))
    fresh = bool(stream.get("fresh", False)) and available and raw_vec is not None
    stale = bool(stream.get("stale", False)) if available else False
    if available and not fresh and not stale and raw_vec is None:
        available = False
    meta = {
        "available": available,
        "fresh": fresh,
        "stale": stale,
        "age_ms": stream.get("age_ms") if available else None,
        "received_at_ms": stream.get("received_at_ms") if available else None,
        "message_timestamp_ms": stream.get("message_timestamp_ms") if available else None,
        "frame_id": _clean_frame_id(stream.get("frame_id")) if available else None,
        "source_topic": stream.get("source_topic") or default_topic,
    }
    # Never present an expired vector as live IMU data.
    return meta, (raw_vec if fresh else None)


def build(snap: dict | None) -> dict:
    snap = snap if isinstance(snap, dict) else {}
    raw_streams = snap.get("streams") if isinstance(snap.get("streams"), dict) else None
    if raw_streams is None:
        # Backward-compatible path for flat test dicts without explicit per-stream blocks.
        raw_streams = {}
        for field, topic in ROS_SOURCE_TOPICS.items():
            vec = _vec3(snap.get(field))
            if vec is not None:
                raw_streams[field] = {
                    "available": bool(snap.get("available", False)),
                    "fresh": bool(snap.get("fresh", False)),
                    "stale": bool(snap.get("stale", False)),
                    "age_ms": snap.get("age_ms"),
                    "received_at_ms": snap.get("received_at_ms"),
                    "message_timestamp_ms": snap.get("message_timestamp_ms"),
                    "frame_id": snap.get(f"{field}_frame_id") or snap.get("frame_id"),
                    "source_topic": topic,
                    "value": vec,
                }

    accel_meta, accel_vec = _normalize_stream(
        raw_streams.get("linear_acceleration"), ROS_SOURCE_TOPICS["linear_acceleration"])
    gyro_meta, gyro_vec = _normalize_stream(
        raw_streams.get("angular_velocity"), ROS_SOURCE_TOPICS["angular_velocity"])

    streams = {
        "linear_acceleration": accel_meta,
        "angular_velocity": gyro_meta,
    }
    present = [meta for meta in streams.values() if meta["available"]]
    live = [meta for meta in streams.values() if meta["fresh"]]
    available = bool(present)
    stale = any(meta["stale"] for meta in present)
    fresh = bool(present) and all(meta["fresh"] for meta in present)

    ages = [meta["age_ms"] for meta in present if meta["age_ms"] is not None]
    received_times = [meta["received_at_ms"] for meta in present if meta["received_at_ms"] is not None]

    # Only report a single top-level frame_id when both vectors are live and share the exact same frame.
    live_frames = [meta["frame_id"] for meta in live]
    common_frame = (
        live_frames[0]
        if len(live_frames) == 2 and live_frames[0] and live_frames[0] == live_frames[1]
        else None
    )

    source_topics = [accel_meta["source_topic"], gyro_meta["source_topic"]]
    data = {
        "timestamp_ms": int(time.time() * 1000),
        "received_at_ms": max(received_times) if received_times else None,
        "fresh": fresh,
        "available": available,
        "age_ms": max(ages) if ages else None,
        "stale": stale,
        "frame_id": common_frame,
        "accel_frame_id": accel_meta["frame_id"],
        "gyro_frame_id": gyro_meta["frame_id"],
        # RealSense camera IMU exposes accel and gyro only; never fabricate orientation.
        "orientation_xyzw": None,
        "euler_rpy_rad": None,
        "linear_acceleration_m_s2": accel_vec,
        "angular_velocity_rad_s": gyro_vec,
        "streams": streams,
        "source_topic": ", ".join(source_topics),
        "source_topics": source_topics,
    }

    if not available:
        data["message"] = "未收到相机 IMU 消息（/camera/camera/accel/sample、/camera/camera/gyro/sample）"
    elif stale and live:
        expired = [name for name, meta in streams.items() if meta["stale"]]
        data["message"] = f"相机 IMU 部分数据已过期: {', '.join(expired)}"
    elif not fresh:
        data["message"] = "相机 IMU 消息已过期"
    elif accel_vec is None:
        data["message"] = "仅收到陀螺仪数据，等待加速度计消息"
    elif gyro_vec is None:
        data["message"] = "仅收到加速度计数据，等待陀螺仪消息"
    return data


def parse_iio_sample(line: str, *, received_at_ms: int | None = None,
                     received_monotonic: float | None = None) -> dict | None:
    """Parse one JSON line from the read-only NUC IIO reader into per-stream entries."""
    try:
        raw = json.loads(line)
    except Exception:
        return None
    if not isinstance(raw, dict):
        return None
    now_ms = int(time.time() * 1000) if received_at_ms is None else int(received_at_ms)
    now_mono = time.monotonic() if received_monotonic is None else float(received_monotonic)
    source_ts_ms = raw.get("ts_ms")
    if isinstance(source_ts_ms, bool) or not isinstance(source_ts_ms, int):
        source_ts_ms = None

    streams = {}
    for field, key, frame_key, limit in (
        ("linear_acceleration", "accel", "accel_frame_id", _MAX_ACCEL_M_S2),
        ("angular_velocity", "gyro", "gyro_frame_id", _MAX_GYRO_RAD_S),
    ):
        vec = _vec3(raw.get(key))
        if vec is not None and all(abs(axis) <= limit for axis in vec):
            streams[field] = {
                "value": {"x": vec[0], "y": vec[1], "z": vec[2]},
                "frame_id": _clean_frame_id(raw.get(frame_key)) or f"iio:{key}_3d",
                "received_at_ms": now_ms,
                "message_timestamp_ms": source_ts_ms,
                "received_monotonic": now_mono,
                "source_topic": IIO_SOURCE_TOPICS[field],
            }
    return streams or None


def snapshot_from_streams(raw_streams: dict, *, now_monotonic: float | None = None,
                          default_topics: dict[str, str] = IIO_SOURCE_TOPICS) -> dict:
    """Build a standard per-stream IMU snapshot dict with independent freshness."""
    now = time.monotonic() if now_monotonic is None else float(now_monotonic)
    streams = {}
    for field in ("linear_acceleration", "angular_velocity"):
        entry = raw_streams.get(field)
        if not entry or entry.get("value") is None:
            streams[field] = {
                "available": False,
                "fresh": False,
                "stale": False,
                "age_ms": None,
                "received_at_ms": None,
                "message_timestamp_ms": None,
                "frame_id": None,
                "source_topic": default_topics[field],
                "value": None,
            }
            continue
        age_ms = max(0, int((now - entry["received_monotonic"]) * 1000))
        fresh = age_ms <= STALE_THRESHOLD_MS
        streams[field] = {
            "available": True,
            "fresh": fresh,
            "stale": not fresh,
            "age_ms": age_ms,
            "received_at_ms": entry["received_at_ms"],
            "message_timestamp_ms": entry["message_timestamp_ms"],
            "frame_id": entry["frame_id"],
            "source_topic": entry.get("source_topic") or default_topics[field],
            "value": dict(entry["value"]) if fresh else None,
        }
    present = [item for item in streams.values() if item["available"]]
    if not present:
        return {"available": False, "fresh": False, "stale": False, "age_ms": None, "streams": streams}
    return {
        "available": True,
        "fresh": all(item["fresh"] for item in present),
        "stale": any(item["stale"] for item in present),
        "age_ms": max(item["age_ms"] for item in present),
        "linear_acceleration": streams["linear_acceleration"]["value"],
        "angular_velocity": streams["angular_velocity"]["value"],
        "streams": streams,
    }


def _load_camera_remote_start() -> dict:
    """Reuse the existing Q5 NUC developer SSH target from config.yaml without duplicating secrets."""
    try:
        import yaml
        config_path = os.environ.get("CONFIG_PATH", str(Path(__file__).with_name("config.yaml")))
        with open(config_path, encoding="utf-8") as handle:
            cfg = yaml.safe_load(handle) or {}
        remote = ((cfg.get("plugins") or {}).get("camera_rgb") or {}).get("remote_start")
        return dict(remote) if isinstance(remote, dict) else {}
    except Exception:
        return {}


def _resolve_iio_target(plugin_config: dict | None) -> dict | None:
    iio_cfg = (plugin_config or {}).get("iio_fallback")
    if not isinstance(iio_cfg, dict) or not iio_cfg.get("enabled", False):
        return None
    fallback = _load_camera_remote_start()
    host = str(iio_cfg.get("host") or os.environ.get("Q5_NUC_HOST") or fallback.get("host") or "")
    user = str(iio_cfg.get("user") or os.environ.get("Q5_NUC_USER") or fallback.get("user") or "")
    password = str(iio_cfg.get("password") or os.environ.get("Q5_NUC_PASSWORD") or fallback.get("password") or "")
    raw_port = iio_cfg.get("port") or os.environ.get("Q5_NUC_PORT") or fallback.get("port") or 2222
    try:
        port = int(raw_port)
    except (TypeError, ValueError):
        return None
    rate_hz = iio_cfg.get("rate_hz", HZ)
    rate_hz = float(rate_hz) if isinstance(rate_hz, (int, float)) and not isinstance(rate_hz, bool) and rate_hz > 0 else HZ
    known_hosts = str(
        iio_cfg.get("known_hosts")
        or os.environ.get("Q5_NUC_SSH_KNOWN_HOSTS")
        or _DEFAULT_KNOWN_HOSTS
    )
    if (not password or not (1 <= port <= 65535) or
            not Path(known_hosts).is_file() or
            not re.fullmatch(r"[A-Za-z0-9.-]+", host) or
            not re.fullmatch(r"[A-Za-z0-9_-]+", user)):
        return None
    return {
        "host": host, "user": user, "port": port, "password": password,
        "rate_hz": min(rate_hz, 50.0), "known_hosts": known_hosts,
    }


def _extract_stream(snap: dict | None, field: str) -> dict | None:
    if not isinstance(snap, dict):
        return None
    streams = snap.get("streams")
    if isinstance(streams, dict) and isinstance(streams.get(field), dict):
        return streams[field]
    return None


def merge_snapshots(ros_snap: dict | None, iio_snap: dict | None) -> dict:
    """Select the freshest source independently for accel and gyro."""
    if iio_snap is None:
        return ros_snap if isinstance(ros_snap, dict) else {}
    merged_streams = {}
    for field, default_topic in ROS_SOURCE_TOPICS.items():
        ros_stream = _extract_stream(ros_snap, field)
        iio_stream = _extract_stream(iio_snap, field)
        if ros_stream and ros_stream.get("fresh"):
            chosen = ros_stream
        elif iio_stream and iio_stream.get("fresh"):
            chosen = iio_stream
        elif ros_stream and ros_stream.get("available"):
            chosen = ros_stream
        elif iio_stream and iio_stream.get("available"):
            chosen = iio_stream
        else:
            chosen = ros_stream or {
                "available": False, "fresh": False, "stale": False,
                "age_ms": None, "received_at_ms": None, "message_timestamp_ms": None,
                "frame_id": None, "source_topic": default_topic, "value": None,
            }
        merged_streams[field] = dict(chosen)

    present = [item for item in merged_streams.values() if item.get("available")]
    if not present:
        return {
            "available": False, "fresh": False, "stale": False,
            "age_ms": None, "received_at_ms": None, "streams": merged_streams,
        }
    ages = [item["age_ms"] for item in present if item.get("age_ms") is not None]
    received_times = [item["received_at_ms"] for item in present if item.get("received_at_ms") is not None]
    return {
        "available": True,
        "fresh": all(item.get("fresh") for item in present),
        "stale": any(item.get("stale") for item in present),
        "age_ms": max(ages) if ages else None,
        "received_at_ms": max(received_times) if received_times else None,
        "linear_acceleration": merged_streams["linear_acceleration"].get("value"),
        "angular_velocity": merged_streams["angular_velocity"].get("value"),
        "streams": merged_streams,
    }


class _RemoteIioReader:
    """Single persistent read-only SSH reader for Q5 NUC RealSense HID-IIO sysfs."""

    def __init__(self, target: dict):
        self._target = target
        self._lock = threading.Lock()
        self._streams: dict[str, dict] = {}
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen | None = None

    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._run, daemon=True, name="q5_imu_iio")
            self._thread.start()

    def stop(self):
        self._stop_event.set()
        with self._lock:
            proc = self._proc
            thread = self._thread
        if proc is not None:
            try:
                proc.terminate()
            except Exception:
                pass
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)
        if proc is not None and proc.poll() is None:
            try:
                proc.kill()
            except Exception:
                pass

    def snapshot(self, *, now_monotonic: float | None = None) -> dict:
        with self._lock:
            raw_streams = {k: dict(v) for k, v in self._streams.items()}
        return snapshot_from_streams(raw_streams, now_monotonic=now_monotonic)

    def _build_ssh_command(self) -> list[str]:
        t = self._target
        remote_cmd = f"python3 -u -c {shlex.quote(_REMOTE_IIO_READER)} {t['rate_hz']:.2f}"
        return [
            "sshpass", "-e", "ssh", "-T",
            "-p", str(t["port"]),
            "-o", "PreferredAuthentications=password",
            "-o", "PubkeyAuthentication=no",
            "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=5",
            "-o", "ServerAliveCountMax=2",
            "-o", "StrictHostKeyChecking=yes",
            "-o", f"UserKnownHostsFile={t['known_hosts']}",
            "-o", "GlobalKnownHostsFile=/dev/null",
            f"{t['user']}@{t['host']}",
            remote_cmd,
        ]

    def _run(self):
        t = self._target
        cmd = self._build_ssh_command()
        env = dict(os.environ, SSHPASS=t["password"])
        logged_error = False
        while not self._stop_event.is_set():
            proc = None
            try:
                proc = subprocess.Popen(
                    cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL, text=True, bufsize=1, env=env,
                )
                with self._lock:
                    self._proc = proc
                assert proc.stdout is not None
                for line in proc.stdout:
                    if self._stop_event.is_set():
                        break
                    parsed = parse_iio_sample(line)
                    if parsed:
                        logged_error = False
                        with self._lock:
                            self._streams.update(parsed)
            except Exception as exc:
                if not logged_error and not self._stop_event.is_set():
                    print(f"[{CARD}] NUC IIO fallback unavailable: {exc}", flush=True)
                    logged_error = True
            finally:
                if proc is not None:
                    try:
                        proc.terminate()
                        proc.wait(timeout=1.5)
                    except Exception:
                        try:
                            proc.kill()
                        except Exception:
                            pass
                with self._lock:
                    if self._proc is proc:
                        self._proc = None
            self._stop_event.wait(5.0)


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        self._client = client
        self._topic = TOPIC.format(ns=namespace)
        rate = (plugin_config or {}).get("publish_rate_hz", HZ)
        self._hz = float(rate) if isinstance(rate, (int, float)) and not isinstance(rate, bool) and rate > 0 else HZ
        self._node = None
        self._pub = None
        target = _resolve_iio_target(plugin_config) if _HAS_ROS2 and executor is not None else None
        self._iio_reader = _RemoteIioReader(target) if target is not None else None
        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(NODE)
                self._pub = self._node.create_publisher(String, self._topic, _QOS)
                self._node.create_timer(1.0 / self._hz, self._tick)
                executor.add_node(self._node)
            except Exception as e:
                print(f"[{CARD}] ROS2 publisher unavailable: {e}", flush=True)
                self._node = None
                self._pub = None

    def _select_snapshot(self) -> dict:
        ros_snap = self._client.sensor_snapshot("imu")
        if self._iio_reader is None:
            return ros_snap
        return merge_snapshots(ros_snap, self._iio_reader.snapshot())

    def _data(self):
        return build(self._select_snapshot())

    def _tick(self):
        if self._pub is None:
            return
        msg = String()
        msg.data = json.dumps(self._data(), ensure_ascii=False, allow_nan=False)
        self._pub.publish(msg)

    def get_tool(self):
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["info", "start", "stop"]},
                },
                "required": ["action"],
                "additionalProperties": False,
            },
            "topic_out": topic_out(self._topic, FMT),
        }

    def start(self):
        """Process-lifetime startup hook (called by Q5Bundle.start_all)."""
        if self._iio_reader is not None:
            self._iio_reader.start()
        return {"state": "running"}

    def stop(self):
        """Process-lifetime shutdown hook (called by Q5Bundle.stop_all)."""
        if self._iio_reader is not None:
            self._iio_reader.stop()
        return {"state": "idle"}

    def dispatch(self, action, args):
        del args
        if action == "start":
            return self.start()
        if action == "stop":
            # Always-on sensor: MCP stop is a no-op so acquisition stays live for q5_bus_bridge.
            return {"state": "idle"}
        if action in ("info", "read", "get", CARD):
            return {
                "state": "running",
                "data": self._data(),
                "topic_out": topic_out(self._topic, FMT),
            }
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
