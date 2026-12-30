"""Read-only Q5 locomotion state card (`state/odom`, `motus.odom/1`).

Subscribes to Q5's 50 Hz wheel odometry topic ``/wr1_base_drive_controller/odom``
(``nav_msgs/Odometry``) on Domain 211, averages twist readings across each 10 Hz
window via ``common.odom.mean_twist``, resolves timestamps via
``common.odom.resolve_stamp_ms``, and forwards both the human-readable JSON
snapshot (``/{ns}/loco/state``) and the canonical ``motus.odom/1`` sample
(``/{ns}/state/odom``) onto Domain 42 through ``q5_media_bridge``.

Aligned with ``x-humanoid/tianyi2.0/loco_state.py`` and ``README_dev.md``.
Keeps the legacy ``odom`` card intact for backward compatibility.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time

from common.odom import build_interface, build_sample, mean_twist, resolve_stamp_ms

try:
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    _HAS_ROS2 = True
    _QOS = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
    )
except Exception:
    Odometry = None
    Node = None
    _HAS_ROS2 = False
    _QOS = None

CARD = "loco_state"
TYPE = "sensor"
NODE = "q5_loco_state"
DEFAULT_SOURCE_TOPIC = "/wr1_base_drive_controller/odom"
DEFAULT_PUBLISH_HZ = 10.0
STALE_THRESHOLD_MS = 1000


def _finite(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    out = float(value)
    return out if math.isfinite(out) else None


def _ros_stamp_ms(msg) -> int | None:
    stamp = getattr(getattr(msg, "header", None), "stamp", None)
    if stamp is None:
        return None
    sec = getattr(stamp, "sec", 0)
    nanosec = getattr(stamp, "nanosec", 0)
    if isinstance(sec, bool) or isinstance(nanosec, bool):
        return None
    try:
        sec_i = int(sec)
        nsec_i = int(nanosec)
    except (TypeError, ValueError):
        return None
    if sec_i == 0 and nsec_i == 0:
        return None
    return sec_i * 1000 + nsec_i // 1_000_000


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _extract_pose(msg, stamp_ms: int) -> tuple[dict | None, float | None]:
    pose_outer = getattr(msg, "pose", None)
    pose_inner = getattr(pose_outer, "pose", None) if pose_outer is not None else None
    pos = getattr(pose_inner, "position", None) if pose_inner is not None else None
    ori = getattr(pose_inner, "orientation", None) if pose_inner is not None else None
    if pos is None or ori is None:
        return None, None
    px, py, pz = _finite(getattr(pos, "x", None)), _finite(getattr(pos, "y", None)), _finite(getattr(pos, "z", None))
    ox = _finite(getattr(ori, "x", None))
    oy = _finite(getattr(ori, "y", None))
    oz = _finite(getattr(ori, "z", None))
    ow = _finite(getattr(ori, "w", None))
    if None in (px, py, pz, ox, oy, oz, ow):
        return None, None
    norm_sq = ox * ox + oy * oy + oz * oz + ow * ow
    if norm_sq <= 1e-12:
        return None, None
    header = getattr(msg, "header", None)
    frame_id = str(getattr(header, "frame_id", "") or "odom")
    child_frame_id = str(getattr(msg, "child_frame_id", "") or "base_link")
    yaw = _quat_to_yaw(ox, oy, oz, ow)
    return {
        "stamp_ms": stamp_ms,
        "frame_id": frame_id,
        "child_frame_id": child_frame_id,
        "position": {"x": px, "y": py, "z": pz},
        "orientation": {"x": ox, "y": oy, "z": oz, "w": ow},
    }, yaw


def _extract_twist(msg) -> list[float | None]:
    """Return 6-axis twist with None on axes not measured by Q5's differential base."""
    twist_outer = getattr(msg, "twist", None)
    twist_inner = getattr(twist_outer, "twist", None) if twist_outer is not None else None
    linear = getattr(twist_inner, "linear", None) if twist_inner is not None else None
    angular = getattr(twist_inner, "angular", None) if twist_inner is not None else None
    vx = _finite(getattr(linear, "x", None)) if linear is not None else None
    wz = _finite(getattr(angular, "z", None)) if angular is not None else None
    # Q5 is a differential-drive wheeled chassis: only forward linear velocity
    # (vx) and yaw rate (wz) are genuinely measured. Keep vy/vz/wx/wy strictly
    # None per README_dev § Odometry (never substitute 0.0).
    return [vx, None, None, None, None, wz]


class _DisplacementTracker:
    """Net displacement relative to the first valid odometry pose."""

    def __init__(self):
        self._origin = None

    def update(self, pose: dict | None, yaw: float | None) -> dict | None:
        if pose is None or yaw is None:
            return None
        if self._origin is None:
            self._origin = {
                "stamp_ms": pose["stamp_ms"],
                "position": dict(pose["position"]),
                "yaw": yaw,
            }
        delta = {
            axis: pose["position"][axis] - self._origin["position"][axis]
            for axis in ("x", "y", "z")
        }
        yaw_delta = yaw - self._origin["yaw"]
        return {
            "stamp_ms": pose["stamp_ms"],
            "frame_id": pose["frame_id"],
            "origin": copy.deepcopy(self._origin),
            "translation": delta,
            "distance": math.hypot(delta["x"], delta["y"], delta["z"]),
            "yaw": math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)),
        }


class Plugin:
    """Always-on Q5 wheel-odometry observer emitting ``motus.odom/1``."""

    def __init__(self, plugin_config, namespace, executor, client):
        cfg = dict(plugin_config or {})
        self._client = client
        self._executor = executor
        self._namespace = namespace
        self._source_topic = str(cfg.get("source_topic", DEFAULT_SOURCE_TOPIC))
        raw_hz = float(cfg.get("publish_rate_hz", DEFAULT_PUBLISH_HZ))
        if not math.isfinite(raw_hz) or not 0.5 <= raw_hz <= 50.0:
            raise ValueError("loco_state.publish_rate_hz must be in [0.5, 50.0]")
        self._hz = raw_hz
        self._period_s = 1.0 / self._hz

        self._state_topic = f"/{namespace}/loco/state"
        self._odom_topic = f"/{namespace}/state/odom"
        self._odom_interface = build_interface(
            provides=["vx", "wz"],
            frame="body",
            rate_hz=self._hz,
            pose_drift="unbounded",
            timing={"stamp_source": "received"},
        )

        self._lock = threading.Lock()
        self._burst: list[list[float | None]] = []
        self._latest_pose: dict | None = None
        self._latest_yaw: float | None = None
        self._latest_vendor_ms: int | None = None
        self._latest_received_ms: int | None = None
        self._latest_received_mono: float | None = None
        self._latest_frame_id = "odom"
        self._latest_child_frame_id = "base_link"
        self._last_publish_mono = 0.0
        self._displacement = _DisplacementTracker()

        self._samples_received = 0
        self._published = 0
        self._publish_errors = 0
        self._last_error = ""
        self._last_state: dict | None = None
        self._last_odom: dict | None = None

        self._running = False
        self._node = None
        self._sub = None

        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(NODE)
                self._sub = self._node.create_subscription(
                    Odometry, self._source_topic, self._on_odom, _QOS
                )
                executor.add_node(self._node)
            except Exception as exc:
                self._last_error = f"ROS2 subscription failed: {exc}"
                if self._node is not None:
                    try:
                        self._node.destroy_node()
                    except Exception:
                        pass
                self._node = None
                self._sub = None

    def _topic_out(self) -> list[dict]:
        return [
            {"topic": self._state_topic, "format": "data/json"},
            {"topic": self._odom_topic, "format": "state/odom"},
        ]

    def get_tool(self) -> dict:
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": (
                f"Q5 轮式里程计状态（常驻采集）：订阅 {self._source_topic}（50 Hz），"
                f"按 {self._hz:g} Hz 窗口平均发布标准 motus.odom/1（state/odom）"
                f"至 {self._odom_topic} 及 JSON 状态至 {self._state_topic}，供 ActuCore navi 闭环使用。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info", "read"]},
                },
                "additionalProperties": False,
            },
            "topic_out": self._topic_out(),
            # Ports are pushed directly onto Domain 42 by q5_media_bridge;
            # exclude from q5_bus_bridge's MCP polling loop to prevent duplicates.
            "x-direct-dds": True,
        }

    def start(self):
        with self._lock:
            self._running = True

    def stop(self):
        with self._lock:
            self._running = False
        if self._node is not None:
            try:
                if self._executor is not None:
                    self._executor.remove_node(self._node)
            except Exception:
                pass
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._sub = None

    def _on_odom(self, msg):
        """ROS2 Odometry callback: accumulate every 50 Hz frame, publish at 10 Hz."""
        now_mono = time.monotonic()
        received_ms = int(time.time() * 1000)
        vendor_ms = _ros_stamp_ms(msg)
        twist = _extract_twist(msg)
        stamp_for_pose = vendor_ms if vendor_ms is not None else received_ms
        pose, yaw = _extract_pose(msg, stamp_for_pose)
        header = getattr(msg, "header", None)
        frame_id = str(getattr(header, "frame_id", "") or "odom")
        child_frame_id = str(getattr(msg, "child_frame_id", "") or "base_link")

        should_publish = False
        with self._lock:
            self._samples_received += 1
            self._burst.append(twist)
            # Bound memory if callbacks arrive while publishing is paused.
            if len(self._burst) > 128:
                del self._burst[:-128]
            self._latest_pose = pose
            self._latest_yaw = yaw
            self._latest_vendor_ms = vendor_ms
            self._latest_received_ms = received_ms
            self._latest_received_mono = now_mono
            self._latest_frame_id = frame_id
            self._latest_child_frame_id = child_frame_id
            if self._running and (
                self._last_publish_mono == 0.0
                or now_mono - self._last_publish_mono >= self._period_s - 1e-6
            ):
                self._last_publish_mono = now_mono
                should_publish = True

        if should_publish:
            self._flush_window()

    def _flush_window(self) -> tuple[dict, dict] | None:
        with self._lock:
            if not self._burst:
                return None
            burst, self._burst = self._burst, []
            pose = copy.deepcopy(self._latest_pose)
            yaw = self._latest_yaw
            vendor_ms = self._latest_vendor_ms
            received_ms = self._latest_received_ms or int(time.time() * 1000)
            frame_id = self._latest_frame_id
            child_frame_id = self._latest_child_frame_id

        avg_twist = mean_twist(burst)
        stamp_ms, provenance = resolve_stamp_ms(
            vendor_ms=vendor_ms,
            received_ms=received_ms,
        )
        if pose is not None:
            pose["stamp_ms"] = stamp_ms
        displacement = self._displacement.update(pose, yaw)

        vx, wz = avg_twist[0], avg_twist[5]
        speed_available = vx is not None and wz is not None
        motion_status = (
            "moving" if (speed_available and (abs(vx) > 0.001 or abs(wz) > 0.001))
            else ("stationary" if speed_available else "unknown")
        )
        state_snap = {
            "timestamp_ms": stamp_ms,
            "received_at_ms": received_ms,
            "available": speed_available,
            "source": "wr1_base_drive_controller",
            "source_topic": self._source_topic,
            "frame_id": frame_id,
            "child_frame_id": child_frame_id,
            "units": {"linear": "m/s", "angular": "rad/s", "length": "m"},
            "position": (
                [pose["position"]["x"], pose["position"]["y"], pose["position"]["z"]]
                if pose is not None else None
            ),
            "yaw": yaw,
            "velocity": [vx, None, None],
            "yaw_speed": wz,
            "v": vx,
            "w": wz,
            "displacement": displacement,
            "motion_status": motion_status,
            "samples": len(burst),
            **provenance,
        }
        odom_sample = build_sample(
            stamp_ms=stamp_ms,
            twist=avg_twist,
            pose=pose,
            vendor={
                "source_topic": self._source_topic,
                "frame_id": frame_id,
                "child_frame_id": child_frame_id,
                "samples": len(burst),
                "motion_status": motion_status,
                **provenance,
            },
        )

        try:
            state_json = json.dumps(state_snap, ensure_ascii=False, allow_nan=False)
            odom_json = json.dumps(odom_sample, ensure_ascii=False, allow_nan=False)
            publisher = getattr(self._client, "publish_loco_state", None)
            if callable(publisher):
                ok = publisher(state_json, odom_json)
                if ok is False:
                    raise RuntimeError("q5_media_bridge unavailable for loco_state")
            with self._lock:
                self._last_state = state_snap
                self._last_odom = odom_sample
                self._published += 1
                self._last_error = ""
        except Exception as exc:
            with self._lock:
                self._publish_errors += 1
                self._last_error = str(exc)
            return None
        return state_snap, odom_sample

    def dispatch(self, action, args):
        del args
        if action == "stop":
            # Canvas lifecycle acknowledgement; keep always-on subscription
            # alive until driver shutdown calls stop() (matches Tianyi 2.0).
            return {"state": "idle", "topic_out": self._topic_out()}
        if action == "start":
            self.start()
        if action in ("read", "get"):
            with self._lock:
                return copy.deepcopy(self._last_state) or {"available": False, "source_topic": self._source_topic}
        if action in ("start", "info"):
            with self._lock:
                running = self._running
                samples = self._samples_received
                published = self._published
                last_state = copy.deepcopy(self._last_state)
                last_odom = copy.deepcopy(self._last_odom)
                recv_mono = self._latest_received_mono
                publish_errors = self._publish_errors
                last_error = self._last_error
            age_ms = (
                max(0, int((time.monotonic() - recv_mono) * 1000))
                if recv_mono is not None else None
            )
            fresh = age_ms is not None and age_ms <= STALE_THRESHOLD_MS
            available = bool(last_state and last_state.get("available") and fresh)
            state = "running" if running else "idle"
            return {
                "state": state,
                "topic_out": self._topic_out(),
                "odom_interface": copy.deepcopy(self._odom_interface),
                "source_topic": self._source_topic,
                "available": available,
                "fresh": fresh,
                "age_ms": age_ms,
                "samples": samples,
                "published": published,
                "publish_errors": publish_errors,
                "last_error": last_error,
                "last": last_odom,
                "data": last_state,
            }
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
