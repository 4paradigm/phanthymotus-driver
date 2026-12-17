"""ROS-free decoder and freshness/liveness tracker for Lynx M20 dual-LiDAR built-in IMUs."""

from __future__ import annotations

import math
from copy import deepcopy
from numbers import Integral

CHANNELS = ("imu201", "imu202")
DEFAULT_TOPICS = {
    "imu201": "/LIDAR/IMU201",
    "imu202": "/LIDAR/IMU202",
}
DEFAULT_STALE_AFTER_S = 3.0
QUAT_NORM_TOLERANCE = 0.01

_GROUPS = (
    ("orientation", "quat", "xyzw", "orientation_covariance"),
    ("angular_velocity", "gyro", "xyz", "angular_velocity_covariance"),
    ("linear_acceleration", "acc", "xyz", "linear_acceleration_covariance"),
)


def _positive_float(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"lidar_imu.{name} must be positive")
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise ValueError(f"lidar_imu.{name} must be positive")
    return result


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _integer(value: object, low: int, high: int) -> int | None:
    if isinstance(value, Integral) and not isinstance(value, bool) and low <= int(value) <= high:
        return int(value)
    return None


def _sequence(value: object) -> list | None:
    if value is None or isinstance(value, (str, bytes, dict)):
        return None
    try:
        return list(value)
    except TypeError:
        return None


def _covariance_unavailable(msg: object, attr: str) -> bool:
    cov = _sequence(getattr(msg, attr, None))
    if not cov:
        return False
    first = _finite_number(cov[0])
    return first is not None and first < 0.0


def _source_header(msg: object) -> dict:
    header = getattr(msg, "header", None)
    frame_id_raw = getattr(header, "frame_id", None)
    frame_id = str(frame_id_raw) if isinstance(frame_id_raw, str) and frame_id_raw else None
    stamp_obj = getattr(header, "stamp", None)
    sec = _integer(getattr(stamp_obj, "sec", None), -2147483648, 2147483647)
    nanosec = _integer(getattr(stamp_obj, "nanosec", None), 0, 999999999)
    stamp = None if (sec is None or nanosec is None or (sec == 0 and nanosec == 0)) else {"sec": sec, "nanosec": nanosec}
    return {"frame_id": frame_id, "stamp": stamp}


def decode_imu_sample(msg: object) -> dict:
    """Decode one sensor_msgs/msg/Imu frame with independent per-group validation."""
    header = _source_header(msg)
    groups: dict[str, dict[str, float] | None] = {}
    issues: dict[str, str] = {}
    unavailable_groups: set[str] = set()

    for field, _prefix, axes, cov_attr in _GROUPS:
        if _covariance_unavailable(msg, cov_attr):
            groups[field] = None
            unavailable_groups.add(field)
            continue
        vector = getattr(msg, field, None)
        if vector is None:
            groups[field] = None
            issues[field] = "missing"
            continue
        parsed: dict[str, float] = {}
        valid = True
        for axis in axes:
            raw = vector.get(axis) if isinstance(vector, dict) else getattr(vector, axis, None)
            num = _finite_number(raw)
            if num is None:
                valid = False
                break
            parsed[axis] = num
        if not valid:
            groups[field] = None
            issues[field] = "invalid_value"
            continue
        if field == "orientation" and not math.isclose(
            math.hypot(parsed["x"], parsed["y"], parsed["z"], parsed["w"]),
            1.0,
            abs_tol=QUAT_NORM_TOLERANCE,
        ):
            groups[field] = None
            issues[field] = "non_unit_quaternion"
            continue
        groups[field] = parsed

    valid_groups = [name for name, val in groups.items() if val is not None]
    # A 6-axis LiDAR IMU marks orientation unavailable via orientation_covariance[0] = -1.
    # Valid gyro + accel with no broken groups is a valid 6-axis reading.
    if not valid_groups:
        quality = "invalid"
    elif not issues and groups["angular_velocity"] is not None and groups["linear_acceleration"] is not None:
        quality = "valid"
    else:
        quality = "partial"

    return {
        "source_header": header,
        "orientation": groups["orientation"],
        "angular_velocity": groups["angular_velocity"],
        "linear_acceleration": groups["linear_acceleration"],
        "orientation_available": groups["orientation"] is not None,
        "unavailable_groups": sorted(unavailable_groups),
        "field_issues": issues,
        "data_quality": quality,
    }


def validate_topics(topics: dict[str, str]) -> dict[str, str]:
    resolved: dict[str, str] = {}
    for channel in CHANNELS:
        topic = topics.get(channel, DEFAULT_TOPICS[channel])
        if not isinstance(topic, str) or not topic.startswith("/") or len(topic) < 2:
            raise ValueError(f"lidar_imu topic for {channel} must start with '/'")
        resolved[channel] = topic
    if len(set(resolved.values())) != len(CHANNELS):
        raise ValueError("lidar_imu channels require distinct robot topics")
    return resolved


class _ChannelState:
    def __init__(self, robot_topic: str):
        self.robot_topic = robot_topic
        self.sample: dict | None = None
        self.received_mono: float | None = None
        self.received_wall: float | None = None
        self.sample_writers: frozenset[bytes] | None = None
        self.sample_count = 0
        self.invalid_count = 0


class LidarImuMonitor:
    """Thread-external state tracker for dual-LiDAR built-in IMUs (201 & 202)."""

    def __init__(self, settings: dict | None, topics: dict[str, str]):
        cfg = dict(settings or {})
        self.stale_after_s = _positive_float(cfg.get("stale_after_s", DEFAULT_STALE_AFTER_S), "stale_after_s")
        self.topics = validate_topics(topics)
        self._channels = {channel: _ChannelState(self.topics[channel]) for channel in CHANNELS}

    def observe(
        self,
        channel: str,
        msg: object,
        now: float,
        wall_time: float,
        writers: frozenset[bytes] | None = None,
    ) -> dict:
        entry = self._channels[channel]
        decoded = decode_imu_sample(msg)
        entry.sample = decoded
        entry.received_mono = now
        entry.received_wall = wall_time
        if writers is not None:
            entry.sample_writers = writers
        entry.sample_count += 1
        if decoded["data_quality"] == "invalid":
            entry.invalid_count += 1
        return decoded

    def sync_writers(self, channel: str, writers: frozenset[bytes]) -> None:
        entry = self._channels[channel]
        if entry.sample_writers != writers:
            entry.sample_writers = None

    def invalidate_writers(self, channel: str) -> None:
        self._channels[channel].sample_writers = None

    def channel_status(
        self,
        channel: str,
        now: float,
        live_writers: frozenset[bytes] | None = None,
    ) -> dict:
        """Compute one channel's status and validated readings without mutating state."""
        entry = self._channels[channel]
        publisher_count = len(live_writers) if live_writers is not None else None
        if live_writers is not None:
            if not live_writers:
                status, age, sample = "no_publisher", None, None
            elif entry.sample_writers is None or live_writers != entry.sample_writers or entry.received_mono is None:
                status, age, sample = "waiting_for_sample", None, None
            else:
                age = max(0.0, now - entry.received_mono)
                if age > self.stale_after_s:
                    status, sample = "stale", None
                elif entry.sample and entry.sample["data_quality"] == "invalid":
                    status, sample = "invalid", entry.sample
                else:
                    status, sample = "received", entry.sample
        elif entry.received_mono is None:
            status, age, sample = "waiting_for_sample", None, None
        else:
            age = max(0.0, now - entry.received_mono)
            if age > self.stale_after_s:
                status, sample = "stale", None
            elif entry.sample and entry.sample["data_quality"] == "invalid":
                status, sample = "invalid", entry.sample
            else:
                status, sample = "received", entry.sample

        fresh = status == "received" and sample is not None
        return {
            "channel": channel,
            "robot_topic": entry.robot_topic,
            "data_status": status,
            "fresh": fresh,
            "age_s": None if age is None else round(age, 3),
            "publisher_count": publisher_count,
            "sample_count": entry.sample_count,
            "invalid_count": entry.invalid_count,
            "received_at_unix_s": entry.received_wall if fresh else None,
            "source_header": deepcopy(sample["source_header"]) if sample is not None else None,
            "orientation": dict(sample["orientation"]) if fresh and sample["orientation"] is not None else None,
            "angular_velocity": dict(sample["angular_velocity"]) if fresh and sample["angular_velocity"] is not None else None,
            "linear_acceleration": dict(sample["linear_acceleration"]) if fresh and sample["linear_acceleration"] is not None else None,
            "data_quality": sample["data_quality"] if sample is not None else None,
            "field_issues": dict(sample["field_issues"]) if sample is not None else {},
        }

    def _aggregate_state(self, statuses: dict[str, dict]) -> str:
        states = [item["data_status"] for item in statuses.values()]
        if "received" in states:
            return "received"
        for candidate in ("stale", "invalid", "waiting_for_sample", "no_publisher"):
            if candidate in states:
                return candidate
        return "no_publisher"

    def change_key(self, now: float, live_writers_by_channel: dict[str, frozenset[bytes]] | None = None) -> tuple:
        key = []
        for channel in CHANNELS:
            writers = live_writers_by_channel.get(channel) if live_writers_by_channel is not None else None
            st = self.channel_status(channel, now, writers)
            key.append((self._channels[channel].sample_count, st["data_status"], st["publisher_count"]))
        return tuple(key)

    def canvas_telemetry(self, now: float, live_writers_by_channel: dict[str, frozenset[bytes]] | None = None) -> dict:
        """Build flat Canvas data/json telemetry with imu201_* and imu202_* prefixes."""
        statuses = {
            channel: self.channel_status(
                channel,
                now,
                live_writers_by_channel.get(channel) if live_writers_by_channel is not None else None,
            )
            for channel in CHANNELS
        }
        payload: dict = {
            "state": self._aggregate_state(statuses),
            "fresh": any(item["fresh"] for item in statuses.values()),
            "all_fresh": all(item["fresh"] for item in statuses.values()),
        }
        for channel in CHANNELS:
            item = statuses[channel]
            prefix = f"{channel}_"
            payload[prefix + "status"] = item["data_status"]
            payload[prefix + "fresh"] = item["fresh"]
            payload[prefix + "age_s"] = item["age_s"]
            if item["publisher_count"] is not None:
                payload[prefix + "publishers"] = item["publisher_count"]
            payload[prefix + "frame_id"] = item["source_header"]["frame_id"] if item["fresh"] and item["source_header"] else None
            for field, short, axes, _cov in _GROUPS:
                vec = item[field]
                for axis in axes:
                    payload[f"{prefix}{short}_{axis}"] = vec[axis] if vec is not None else None
            if item["field_issues"]:
                payload[prefix + "field_issues"] = item["field_issues"]
        return payload

    def snapshot(
        self,
        now: float,
        output_topic: str,
        live_writers_by_channel: dict[str, frozenset[bytes]] | None = None,
    ) -> dict:
        statuses = {
            channel: self.channel_status(
                channel,
                now,
                live_writers_by_channel.get(channel) if live_writers_by_channel is not None else None,
            )
            for channel in CHANNELS
        }
        return {
            "state": self._aggregate_state(statuses),
            "fresh": any(item["fresh"] for item in statuses.values()),
            "all_fresh": all(item["fresh"] for item in statuses.values()),
            "topic": output_topic,
            "channels": statuses,
        }
