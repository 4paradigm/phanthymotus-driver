"""Read-only Q5 IMU sensor card.

Primary source: RealSense ROS 2 topics `/camera/camera/accel/sample` and
`/camera/camera/gyro/sample` via `Q5SdkClient.sensor_snapshot("imu")`.

Fallback source (configurable via `configSchema` / `action: "config"`,
`Q5_IMU_SSH_*` environment variables, or `config.yaml`, following Tianyi's
`ext_mic` pattern): read-only HID-IIO sysfs (`accel_3d` / `gyro_3d`) over SSH
for Q5 deployments where the container's `/sys` mount is read-only.

RealSense D455 exposes a 6-axis IMU without orientation, so
`orientation_xyzw` and `euler_rpy_rad` are always `None`.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import subprocess
import threading
import time

from q5_sdk_client import IMU_SOURCE_TOPICS, IMU_STALE_THRESHOLD_MS, empty_imu_stream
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
DESC = "Q5 相机 IMU：RealSense 线加速度与角速度实时数据（10 Hz，只读，无姿态输出；支持共享 SSH 配置回退读取 HID-IIO；常驻采集，start/stop 不中断）"

DEFAULT_SSH_HOST = "192.168.8.100"
DEFAULT_SSH_PORT = 2222
DEFAULT_SSH_USER = "developer"
DEFAULT_SSH_PASS = "developer"
DEFAULT_KNOWN_HOSTS_PATH = "/tmp/q5-imu-ssh-known_hosts"

SSH_ENV_KEYS = {
    "ssh_host": "Q5_IMU_SSH_HOST",
    "ssh_port": "Q5_IMU_SSH_PORT",
    "ssh_user": "Q5_IMU_SSH_USER",
    "ssh_pass": "Q5_IMU_SSH_PASS",
}

IIO_SOURCE_TOPICS = {
    "linear_acceleration": "ssh-iio://accel_3d",
    "angular_velocity": "ssh-iio://gyro_3d",
}

IIO_MAX_ABS_VALUE = 10000.0
_SSH_HOST_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._:-]*$")
_SSH_USER_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9._-]*$")
_SSH_BACKOFF_SCHEDULE = (2.0, 4.0, 8.0, 10.0)

_REMOTE_IIO_SCRIPT = r"""import json, sys, time
from pathlib import Path

hz = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
period = 1.0 / (hz if hz > 0 else 10.0)

devices = {}
for path in sorted(Path("/sys/bus/iio/devices").glob("iio:device*")):
    name_file = path / "name"
    if name_file.exists():
        devices[name_file.read_text().strip()] = path

accel_dir = devices.get("accel_3d")
gyro_dir = devices.get("gyro_3d")
if accel_dir is None or gyro_dir is None:
    sys.stderr.write("missing accel_3d or gyro_3d IIO device\n")
    sys.exit(2)

def _read_float(path, default=None):
    if not path.exists():
        if default is not None:
            return default
        raise FileNotFoundError(str(path))
    return float(path.read_text().strip())

accel_scale = _read_float(accel_dir / "in_accel_scale")
accel_offset = _read_float(accel_dir / "in_accel_offset", 0.0)
gyro_scale = _read_float(gyro_dir / "in_anglvel_scale")
gyro_offset = _read_float(gyro_dir / "in_anglvel_offset", 0.0)

try:
    while True:
        t0 = time.monotonic()
        accel = [
            (_read_float(accel_dir / f"in_accel_{axis}_raw") + accel_offset) * accel_scale
            for axis in ("x", "y", "z")
        ]
        gyro = [
            (_read_float(gyro_dir / f"in_anglvel_{axis}_raw") + gyro_offset) * gyro_scale
            for axis in ("x", "y", "z")
        ]
        payload = {"ts_ms": int(time.time() * 1000), "accel": accel, "gyro": gyro}
        sys.stdout.write(json.dumps(payload, separators=(",", ":")) + "\n")
        sys.stdout.flush()
        remaining = period - (time.monotonic() - t0)
        if remaining > 0:
            time.sleep(remaining)
except (BrokenPipeError, KeyboardInterrupt):
    sys.exit(0)
"""


def _vec3(raw) -> list[float] | None:
    if not isinstance(raw, dict):
        return None
    axes = []
    for axis in ("x", "y", "z"):
        value = raw.get(axis)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        value = float(value)
        if not math.isfinite(value):
            return None
        axes.append(value)
    return axes


def _parse_iio_vec3(raw) -> dict[str, float] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        return None
    coords = []
    for item in raw:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            return None
        value = float(item)
        if not math.isfinite(value) or abs(value) > IIO_MAX_ABS_VALUE:
            return None
        coords.append(value)
    return {"x": coords[0], "y": coords[1], "z": coords[2]}


def _parse_iio_line(line: str) -> dict | None:
    if not isinstance(line, str):
        return None
    text = line.strip()
    if not text:
        return None
    try:
        obj = json.loads(text)
    except Exception:
        return None
    if not isinstance(obj, dict):
        return None
    ts_raw = obj.get("ts_ms")
    ts_ms = ts_raw if isinstance(ts_raw, int) and not isinstance(ts_raw, bool) and ts_raw > 0 else None
    return {
        "linear_acceleration": _parse_iio_vec3(obj.get("accel")),
        "angular_velocity": _parse_iio_vec3(obj.get("gyro")),
        "message_timestamp_ms": ts_ms,
    }


def _validate_ssh_config(ssh_host, ssh_port, ssh_user, ssh_pass) -> dict:
    if not isinstance(ssh_host, str):
        raise ValueError("ssh_host must be a string")
    host = ssh_host.strip()
    if host and not _SSH_HOST_RE.fullmatch(host):
        raise ValueError("invalid ssh_host")

    if isinstance(ssh_port, bool):
        raise ValueError("ssh_port must be an integer between 1 and 65535")
    if isinstance(ssh_port, int):
        port = ssh_port
    elif isinstance(ssh_port, str) and ssh_port.strip().isdigit():
        port = int(ssh_port.strip())
    else:
        raise ValueError("ssh_port must be an integer between 1 and 65535")
    if not (1 <= port <= 65535):
        raise ValueError("ssh_port must be between 1 and 65535")

    if not isinstance(ssh_user, str):
        raise ValueError("ssh_user must be a string")
    user = ssh_user.strip()
    if host and not _SSH_USER_RE.fullmatch(user):
        raise ValueError("invalid ssh_user")

    if not isinstance(ssh_pass, str):
        raise ValueError("ssh_pass must be a string")
    if any(ch in ssh_pass for ch in ("\x00", "\r", "\n")):
        raise ValueError("ssh_pass contains invalid control characters")
    if host and not ssh_pass:
        raise ValueError("ssh_pass is required when ssh_host is set")

    return {
        "ssh_host": host,
        "ssh_port": port,
        "ssh_user": user,
        "ssh_pass": ssh_pass,
    }


def _resolve_initial_ssh_config(plugin_config: dict | None) -> dict:
    cfg = plugin_config if isinstance(plugin_config, dict) else {}
    defaults = {
        "ssh_host": "",
        "ssh_port": DEFAULT_SSH_PORT,
        "ssh_user": DEFAULT_SSH_USER,
        "ssh_pass": DEFAULT_SSH_PASS,
    }
    resolved = {}
    for key, env_name in SSH_ENV_KEYS.items():
        if env_name in os.environ:
            resolved[key] = os.environ[env_name]
        elif key in cfg:
            resolved[key] = cfg[key]
        else:
            resolved[key] = defaults[key]
    return _validate_ssh_config(
        resolved["ssh_host"],
        resolved["ssh_port"],
        resolved["ssh_user"],
        resolved["ssh_pass"],
    )


def _redact_secret(text: str, secret: str) -> str:
    value = str(text)
    if secret:
        value = value.replace(secret, "***")
    return value


def _build_ssh_command(cfg: dict, hz: float, known_hosts_path: str = DEFAULT_KNOWN_HOSTS_PATH) -> tuple[list[str], dict[str, str]]:
    validated = _validate_ssh_config(
        cfg.get("ssh_host", ""),
        cfg.get("ssh_port", DEFAULT_SSH_PORT),
        cfg.get("ssh_user", DEFAULT_SSH_USER),
        cfg.get("ssh_pass", ""),
    )
    if not validated["ssh_host"]:
        raise ValueError("ssh_host is required to build SSH command")
    safe_hz = float(hz) if isinstance(hz, (int, float)) and not isinstance(hz, bool) and hz > 0 else HZ
    cmd = [
        "sshpass", "-e", "ssh", "-T",
        "-p", str(validated["ssh_port"]),
        "-o", "BatchMode=no",
        "-o", "PreferredAuthentications=password",
        "-o", "PubkeyAuthentication=no",
        "-o", "ConnectTimeout=5",
        "-o", "ServerAliveInterval=5",
        "-o", "ServerAliveCountMax=3",
        "-o", "StrictHostKeyChecking=accept-new",
        "-o", f"UserKnownHostsFile={known_hosts_path}",
        "--",
        f"{validated['ssh_user']}@{validated['ssh_host']}",
        "python3", "-", f"{safe_hz:.3f}",
    ]
    env = dict(os.environ)
    env["SSHPASS"] = validated["ssh_pass"]
    return cmd, env


class _RemoteIioReader:
    """Read-only background SSH reader for Q5 HID-IIO accel_3d and gyro_3d sysfs."""

    def __init__(
        self,
        cfg: dict,
        hz: float = HZ,
        *,
        popen_factory=subprocess.Popen,
        known_hosts_path: str | None = None,
    ):
        self._cfg = _validate_ssh_config(
            cfg.get("ssh_host", ""),
            cfg.get("ssh_port", DEFAULT_SSH_PORT),
            cfg.get("ssh_user", DEFAULT_SSH_USER),
            cfg.get("ssh_pass", ""),
        )
        self._hz = float(hz) if isinstance(hz, (int, float)) and not isinstance(hz, bool) and hz > 0 else HZ
        self._popen_factory = popen_factory
        self._known_hosts_path = known_hosts_path or DEFAULT_KNOWN_HOSTS_PATH
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc = None
        self._streams: dict[str, dict] = {}
        self._failures = 0

    def is_running(self) -> bool:
        with self._lock:
            return self._thread is not None and self._thread.is_alive() and not self._stop_event.is_set()

    def start(self) -> None:
        if not self._cfg["ssh_host"]:
            return
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            thread = threading.Thread(target=self._run, daemon=True, name="q5_imu_ssh_iio")
            self._thread = thread
            thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop_event.set()
        with self._lock:
            proc = self._proc
            thread = self._thread
        if proc is not None:
            try:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=0.5)
                    except Exception:
                        proc.kill()
            except Exception:
                pass
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=timeout)
        with self._lock:
            if self._proc is proc:
                self._proc = None
            if self._thread is thread and not thread.is_alive():
                self._thread = None

    def ingest_line(self, line: str) -> bool:
        if not isinstance(line, str):
            return False
        text = line.strip()
        if not text:
            return False
        try:
            raw_obj = json.loads(text)
        except Exception:
            return False
        if not isinstance(raw_obj, dict):
            return False

        parsed = _parse_iio_line(text)
        if parsed is None:
            return False

        now_monotonic = time.monotonic()
        received_at_ms = int(time.time() * 1000)
        message_ts_ms = parsed["message_timestamp_ms"]
        accepted = False
        with self._lock:
            for field, raw_key in (("linear_acceleration", "accel"), ("angular_velocity", "gyro")):
                vec = parsed[field]
                if vec is not None:
                    self._streams[field] = {
                        "value": vec,
                        "frame_id": None,
                        "received_at_ms": received_at_ms,
                        "message_timestamp_ms": message_ts_ms,
                        "received_monotonic": now_monotonic,
                        "source_topic": IIO_SOURCE_TOPICS[field],
                    }
                    accepted = True
                elif raw_key in raw_obj:
                    # Explicitly invalid/non-finite vector invalidates any cached sample.
                    self._streams.pop(field, None)
        return accepted

    def _log_failure(self, detail: str) -> None:
        self._failures += 1
        if self._failures == 1 or self._failures % 10 == 0:
            safe = _redact_secret(detail.strip(), self._cfg["ssh_pass"])
            print(f"[{CARD}] ssh-iio fallback failed ({self._failures}): {safe}", flush=True)

    def _run(self) -> None:
        secret = self._cfg["ssh_pass"]
        backoff_idx = 0
        while not self._stop_event.is_set():
            proc = None
            err_detail = ""
            got_sample = False
            try:
                cmd, env = _build_ssh_command(self._cfg, self._hz, self._known_hosts_path)
                proc = self._popen_factory(
                    cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    env=env,
                )
                with self._lock:
                    if self._stop_event.is_set():
                        try:
                            proc.terminate()
                        except Exception:
                            pass
                        break
                    self._proc = proc
                if proc.stdin is not None:
                    try:
                        proc.stdin.write(_REMOTE_IIO_SCRIPT)
                        proc.stdin.close()
                    except OSError:
                        pass
                if proc.stdout is not None:
                    for line in proc.stdout:
                        if self._stop_event.is_set():
                            break
                        if self.ingest_line(line):
                            got_sample = True
                            self._failures = 0
                            backoff_idx = 0
                if proc.stderr is not None and not self._stop_event.is_set():
                    try:
                        err_detail = proc.stderr.read() or ""
                    except Exception:
                        err_detail = ""
                rc = proc.wait(timeout=1.0)
                if not self._stop_event.is_set() and (rc != 0 or not got_sample):
                    detail = err_detail or f"ssh exited with status {rc}"
                    self._log_failure(detail)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self._log_failure(_redact_secret(str(exc), secret))
            finally:
                if proc is not None:
                    try:
                        if proc.poll() is None:
                            proc.terminate()
                    except Exception:
                        pass
                    for pipe in (proc.stdin, proc.stdout, proc.stderr):
                        if pipe is not None:
                            try:
                                pipe.close()
                            except Exception:
                                pass
                with self._lock:
                    if self._proc is proc:
                        self._proc = None

            if self._stop_event.is_set():
                break
            delay = _SSH_BACKOFF_SCHEDULE[min(backoff_idx, len(_SSH_BACKOFF_SCHEDULE) - 1)]
            backoff_idx += 1
            self._stop_event.wait(delay)

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            raw_streams = {k: dict(v) for k, v in self._streams.items()}

        streams = {}
        for field, source_topic in IIO_SOURCE_TOPICS.items():
            stream = empty_imu_stream(source_topic)
            entry = raw_streams.get(field)
            if entry and entry.get("value") is not None:
                age_ms = max(0, round((now - entry["received_monotonic"]) * 1000))
                fresh = age_ms <= IMU_STALE_THRESHOLD_MS
                stream.update({
                    "available": True,
                    "fresh": fresh,
                    "stale": not fresh,
                    "age_ms": age_ms,
                    "received_at_ms": entry["received_at_ms"],
                    "message_timestamp_ms": entry["message_timestamp_ms"],
                    "frame_id": None,
                    "source_topic": entry.get("source_topic") or source_topic,
                    "value": dict(entry["value"]) if fresh else None,
                })
            streams[field] = stream

        present = [item for item in streams.values() if item["available"]]
        if not present:
            return {
                "available": False,
                "fresh": False,
                "stale": False,
                "age_ms": None,
                "received_at_ms": None,
                "streams": streams,
            }

        received_times = [item["received_at_ms"] for item in present if item["received_at_ms"] is not None]
        return {
            "available": True,
            "fresh": all(item["fresh"] for item in streams.values()),
            "stale": any(item["stale"] for item in present),
            "age_ms": max(item["age_ms"] for item in present if item["age_ms"] is not None),
            "received_at_ms": min(received_times) if received_times else None,
            "streams": streams,
        }


def _split_stream(stream: dict | None, default_topic: str) -> tuple[dict, list[float] | None]:
    meta = empty_imu_stream(default_topic)
    if isinstance(stream, dict):
        for key in meta:
            if key != "value" and key in stream:
                meta[key] = stream[key]
        meta["source_topic"] = stream.get("source_topic") or default_topic
        meta["available"] = bool(meta["available"])
        meta["fresh"] = bool(meta["fresh"])
        meta["stale"] = bool(meta["stale"])
    vec = _vec3(stream.get("value")) if isinstance(stream, dict) and meta["available"] and meta["fresh"] else None
    meta.pop("value")
    return meta, vec


def _normalize_stream(stream: dict | None, default_topic: str) -> dict:
    meta = empty_imu_stream(default_topic)
    if isinstance(stream, dict):
        for key in meta:
            if key in stream:
                meta[key] = stream[key]
        meta["source_topic"] = stream.get("source_topic") or default_topic
        meta["available"] = bool(meta["available"])
        meta["fresh"] = bool(meta["fresh"])
        meta["stale"] = bool(meta["stale"])
        if meta["available"] and meta["fresh"]:
            vec = _vec3(stream.get("value"))
            if vec is None:
                meta["value"] = None
                meta["fresh"] = False
            else:
                meta["value"] = {"x": vec[0], "y": vec[1], "z": vec[2]}
        else:
            meta["value"] = None
    return meta


def merge_snapshots(ros_snap: dict | None, iio_snap: dict | None) -> dict:
    """Merge primary ROS 2 and fallback SSH-IIO snapshots independently per vector."""
    ros_streams = ros_snap.get("streams") if isinstance(ros_snap, dict) and isinstance(ros_snap.get("streams"), dict) else {}
    iio_streams = iio_snap.get("streams") if isinstance(iio_snap, dict) and isinstance(iio_snap.get("streams"), dict) else {}

    merged = {}
    for field, ros_topic in IMU_SOURCE_TOPICS.items():
        ros_s = _normalize_stream(ros_streams.get(field), ros_topic)
        iio_s = _normalize_stream(iio_streams.get(field), IIO_SOURCE_TOPICS[field])

        if ros_s["fresh"] and ros_s["value"] is not None:
            chosen = ros_s
        elif iio_s["fresh"] and iio_s["value"] is not None:
            chosen = iio_s
        elif ros_s["available"]:
            chosen = ros_s
        elif iio_s["available"]:
            chosen = iio_s
        else:
            chosen = empty_imu_stream(ros_topic)
        merged[field] = chosen

    present = [item for item in merged.values() if item["available"]]
    if not present:
        return {
            "available": False,
            "fresh": False,
            "stale": False,
            "age_ms": None,
            "received_at_ms": None,
            "streams": merged,
        }

    ages = [item["age_ms"] for item in present if item.get("age_ms") is not None]
    received_times = [item["received_at_ms"] for item in present if item.get("received_at_ms") is not None]
    return {
        "available": True,
        "fresh": all(item["fresh"] for item in merged.values()),
        "stale": any(item["stale"] for item in merged.values()),
        "age_ms": max(ages) if ages else None,
        "received_at_ms": min(received_times) if received_times else None,
        "streams": merged,
    }


def build(snap: dict | None) -> dict:
    snap = snap if isinstance(snap, dict) else {}
    raw_streams = snap.get("streams") if isinstance(snap.get("streams"), dict) else {}
    accel_meta, accel_vec = _split_stream(
        raw_streams.get("linear_acceleration"), IMU_SOURCE_TOPICS["linear_acceleration"])
    gyro_meta, gyro_vec = _split_stream(
        raw_streams.get("angular_velocity"), IMU_SOURCE_TOPICS["angular_velocity"])

    streams = {
        "linear_acceleration": accel_meta,
        "angular_velocity": gyro_meta,
    }
    available = bool(snap.get("available", False))
    fresh = bool(snap.get("fresh", False))
    stale = bool(snap.get("stale", False))

    # Only report a top-level frame_id when both live vectors share the exact same frame.
    common_frame = (
        accel_meta["frame_id"]
        if fresh and accel_meta["frame_id"] and accel_meta["frame_id"] == gyro_meta["frame_id"]
        else None
    )

    data = {
        "timestamp_ms": int(time.time() * 1000),
        "received_at_ms": snap.get("received_at_ms"),
        "fresh": fresh,
        "available": available,
        "age_ms": snap.get("age_ms"),
        "stale": stale,
        "frame_id": common_frame,
        "accel_frame_id": accel_meta["frame_id"],
        "gyro_frame_id": gyro_meta["frame_id"],
        # RealSense D455 camera IMU exposes accel and gyro only; never fabricate orientation.
        "orientation_xyzw": None,
        "euler_rpy_rad": None,
        "linear_acceleration_m_s2": accel_vec,
        "angular_velocity_rad_s": gyro_vec,
        "streams": streams,
        "source_topics": [accel_meta["source_topic"], gyro_meta["source_topic"]],
    }

    if not available:
        data["message"] = "未收到相机 IMU 消息（/camera/camera/accel/sample、/camera/camera/gyro/sample）"
    elif stale and (accel_meta["fresh"] or gyro_meta["fresh"]):
        expired = [name for name, meta in streams.items() if meta["stale"]]
        data["message"] = f"相机 IMU 部分数据已过期: {', '.join(expired)}"
    elif stale:
        data["message"] = "相机 IMU 消息已过期"
    elif accel_vec is None:
        data["message"] = "仅收到陀螺仪数据，等待加速度计消息"
    elif gyro_vec is None:
        data["message"] = "仅收到加速度计数据，等待陀螺仪消息"
    return data


def _build_config_schema() -> dict:
    return {
        "type": "object",
        "properties": {
            "ssh_host": {
                "type": "string",
                "scope": "shared",
                "description": "Remote NUC host for read-only HID-IIO IMU fallback (empty string disables fallback)",
                "default": DEFAULT_SSH_HOST,
            },
            "ssh_port": {
                "type": "integer",
                "minimum": 1,
                "maximum": 65535,
                "scope": "shared",
                "description": "SSH port for the Q5 developer container",
                "default": DEFAULT_SSH_PORT,
            },
            "ssh_user": {
                "type": "string",
                "scope": "shared",
                "description": "SSH username for the Q5 developer container",
                "default": DEFAULT_SSH_USER,
            },
            "ssh_pass": {
                "type": "string",
                "format": "password",
                "x-sensitive": False,  # Fixed documented factory default, matching ext_mic convention.
                "scope": "shared",
                "description": "SSH password for the Q5 developer container",
                "default": DEFAULT_SSH_PASS,
            },
        },
    }


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        self._client = client
        self._topic = TOPIC.format(ns=namespace)
        rate = (plugin_config or {}).get("publish_rate_hz", HZ)
        self._hz = float(rate) if isinstance(rate, (int, float)) and not isinstance(rate, bool) and rate > 0 else HZ
        self._ssh_cfg = _resolve_initial_ssh_config(plugin_config)
        self._cfg_lock = threading.Lock()
        self._iio_reader = _RemoteIioReader(self._ssh_cfg, self._hz) if self._ssh_cfg["ssh_host"] else None
        self._node = None
        self._pub = None
        self._publish_errors = 0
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

    def _data(self):
        ros_snap = self._client.sensor_snapshot("imu")
        with self._cfg_lock:
            reader = self._iio_reader
        iio_snap = reader.snapshot() if reader is not None else None
        return build(merge_snapshots(ros_snap, iio_snap))

    def _tick(self):
        if self._pub is None:
            return
        try:
            payload = json.dumps(self._data(), ensure_ascii=False, allow_nan=False)
            msg = String()
            msg.data = payload
            self._pub.publish(msg)
            self._publish_errors = 0
        except Exception as exc:
            # An exception escaping a timer callback stops the bundle's executor.
            self._publish_errors += 1
            if self._publish_errors == 1 or self._publish_errors % 100 == 0:
                print(f"[{CARD}] publish skipped ({self._publish_errors}): {exc}", flush=True)

    def get_tool(self):
        config_schema = _build_config_schema()
        action_settings = copy.deepcopy(config_schema["properties"])
        for field in action_settings.values():
            field.pop("default", None)
            field.pop("scope", None)
        properties = {
            "action": {"type": "string", "enum": ["info", "start", "stop", "config"]},
        }
        properties.update(action_settings)
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": properties,
                "required": ["action"],
                "additionalProperties": False,
            },
            "configSchema": config_schema,
            "topic_out": topic_out(self._topic, FMT),
        }

    def start(self):
        with self._cfg_lock:
            reader = self._iio_reader
        if reader is not None:
            reader.start()
        # Deliberately always report "running" per README_dev.md; availability lives in data.available.
        return {"state": "running"}

    def stop(self):
        with self._cfg_lock:
            reader = self._iio_reader
        if reader is not None:
            reader.stop()
        return {"state": "idle"}

    def _apply_config(self, args: dict | None) -> dict:
        updates = args if isinstance(args, dict) else {}
        with self._cfg_lock:
            merged = dict(self._ssh_cfg)
            for key in SSH_ENV_KEYS:
                if key in updates:
                    merged[key] = updates[key]
            # Validate before stopping or replacing the current reader.
            validated = _validate_ssh_config(
                merged["ssh_host"],
                merged["ssh_port"],
                merged["ssh_user"],
                merged["ssh_pass"],
            )
            old_reader = self._iio_reader
            self._ssh_cfg = validated
            new_reader = _RemoteIioReader(validated, self._hz) if validated["ssh_host"] else None
            self._iio_reader = new_reader

        if old_reader is not None:
            old_reader.stop()
        if new_reader is not None:
            new_reader.start()
        return {
            "configured": True,
            "ssh_host": validated["ssh_host"],
            "ssh_port": validated["ssh_port"],
            "ssh_user": validated["ssh_user"],
            "fallback_enabled": bool(validated["ssh_host"]),
        }

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "stop":
            # Always-on sensor: canvas stop is a lifecycle no-op so q5_bus_bridge stays live.
            return {"state": "idle"}
        if action == "config":
            return self._apply_config(args)
        if action in ("info", "read", "get", CARD):
            return {
                "state": "running",
                "data": self._data(),
                "topic_out": topic_out(self._topic, FMT),
            }
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
