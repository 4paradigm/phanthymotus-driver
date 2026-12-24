"""ActuCore motus.control/1 18-DoF whole-body joint_position sink for Kuavo 5-W.

Single ControlSink atomically dispatches one 18-DoF upper/lower-body command
per tick (preventing cross-card clock tearing):
- indices ``0..3``  (``torso``): ``knee_joint``, ``leg_joint``,
  ``waist_pitch_joint``, ``waist_yaw_joint`` -> ROS 1 ``/lb_leg_traj`` (deg)
- indices ``4..17`` (``left_arm``, ``right_arm``): ``zarm_l1_joint..l7``,
  ``zarm_r1_joint..r7`` -> ROS 1 ``/kuavo_arm_traj`` (deg)

Design guarantees:
- No flying wires: ``start()`` requires an explicit absolute ``input_topic``.
- Fail-closed limits: never publishes fabricated +/-pi limits when live
  ``sensors.joint_bounds('leg')`` / ``sensors.joint_bounds('arm')`` are
  unverified; ``info()`` omits ``control_interface`` until verified (unless
  explicitly in ``dry_run`` mode).
- Reuses ``ControlSink`` native freshness, watchdog, step clamping and TTL
  enforcement without touching private sink attributes.
- Publishes verified runtime URDF on a latched ROS 2 topic via
  ``common.control.LatchedUrdfPublisher`` so ActuCore ``spatial_action_sequence``
  needs no separate ``model`` card on the canvas.
"""

from __future__ import annotations

import json
import math
import threading
import time

from common.control import ControlSink, LatchedUrdfPublisher

TORSO_JOINT_NAMES = (
    "knee_joint",
    "leg_joint",
    "waist_pitch_joint",
    "waist_yaw_joint",
)
ARM_JOINT_NAMES = tuple(
    f"zarm_{side}{i}_joint" for side in ("l", "r") for i in range(1, 8)
)
HEAD_JOINT_NAMES = ("zhead_1_joint", "zhead_2_joint")
WHOLE_BODY_JOINT_NAMES = TORSO_JOINT_NAMES + ARM_JOINT_NAMES + HEAD_JOINT_NAMES
TORSO_DOF = len(TORSO_JOINT_NAMES)  # 4
ARM_DOF = len(ARM_JOINT_NAMES)      # 14
HEAD_DOF = len(HEAD_JOINT_NAMES)    # 2
DOF = len(WHOLE_BODY_JOINT_NAMES)   # 20

# Kuavo 5-W v63 head soft bounds (2-3 deg braking margin inside hardware ±30° yaw / ±25° pitch)
HEAD_BOUNDS_RAD = (
    (math.radians(-28.0), math.radians(28.0)),
    (math.radians(-22.0), math.radians(22.0)),
)
DEFAULT_HEAD_MAX_SPEED_RAD_S = 0.45

CARD_CONTROL_MODE = 3
DEFAULT_EXPECTED_HZ = 50.0
MAX_HZ = 100.0
WATCHDOG_MS = 400
MAX_OBS_AGE_MS = 1000
MAX_COMMAND_TTL_MS = 400

DEFAULT_TORSO_MAX_SPEED_RAD_S = 0.35
DEFAULT_ARM_MAX_SPEED_RAD_S = 1.0
BOUNDS_CACHE_TTL_S = 0.5

_DRY_RUN_LOWER = tuple([-math.pi] * DOF)
_DRY_RUN_UPPER = tuple([math.pi] * DOF)


def _qos_best_effort():
    try:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        return QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
    except Exception:
        return 1


def build_descriptor(
    leg_bounds=None,
    arm_bounds=None,
    *,
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    torso_max_speed_rad_s: float = DEFAULT_TORSO_MAX_SPEED_RAD_S,
    arm_max_speed_rad_s: float = DEFAULT_ARM_MAX_SPEED_RAD_S,
    head_max_speed_rad_s: float = DEFAULT_HEAD_MAX_SPEED_RAD_S,
    urdf_topic: str = "",
    dry_run: bool = False,
) -> dict:
    """Build a motus.control/1 descriptor for Kuavo 5-W 20-DoF whole-body servo (torso + dual arms + head)."""
    if leg_bounds and len(leg_bounds) == TORSO_DOF and arm_bounds and len(arm_bounds) == ARM_DOF:
        combined = list(leg_bounds) + list(arm_bounds) + list(HEAD_BOUNDS_RAD)
        lower = [float(lo) for lo, _ in combined]
        upper = [float(hi) for _, hi in combined]
    elif dry_run:
        lower = list(_DRY_RUN_LOWER)
        upper = list(_DRY_RUN_UPPER)
    else:
        raise ValueError("verified leg_bounds (4) and arm_bounds (14) are required for live descriptor")

    period = 1.0 / float(expected_hz)
    torso_step = float(torso_max_speed_rad_s) * period
    arm_step = float(arm_max_speed_rad_s) * period
    head_step = float(head_max_speed_rad_s) * period
    max_delta = [torso_step] * TORSO_DOF + [arm_step] * ARM_DOF + [head_step] * HEAD_DOF
    max_vel = (
        [max(float(torso_max_speed_rad_s), torso_step * MAX_HZ)] * TORSO_DOF
        + [max(float(arm_max_speed_rad_s), arm_step * MAX_HZ)] * ARM_DOF
        + [max(float(head_max_speed_rad_s), head_step * MAX_HZ)] * HEAD_DOF
    )
    descriptor = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": DOF,
        "joint_names": list(WHOLE_BODY_JOINT_NAMES),
        "units": {"angle": "rad", "time": "s"},
        "base_axes": {"forward": "+x", "left": "+y", "up": "+z"},
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_vel,
            "max_delta_per_step": max_delta,
        },
        "groups": [
            {"name": "torso", "offset": 0, "count": 4, "unit": "rad", "resource": "lower_body", "cost_tier": 1},
            {"name": "left_arm", "offset": 4, "count": 7, "unit": "rad", "resource": "arm_l", "cost_tier": 0},
            {"name": "right_arm", "offset": 11, "count": 7, "unit": "rad", "resource": "arm_r", "cost_tier": 0},
            {"name": "head", "offset": 18, "count": 2, "unit": "rad", "resource": "head", "cost_tier": 0},
        ],
        "rate": {
            "expected_hz": float(expected_hz),
            "max_hz": MAX_HZ,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
            "max_command_ttl_ms": MAX_COMMAND_TTL_MS,
        },
        "force_torque": None,
    }
    if urdf_topic:
        descriptor["urdf_topic"] = str(urdf_topic)
    if dry_run:
        descriptor["dry_run"] = True
    return descriptor


class WholeBodyServo:
    """Single-ControlSink 18-DoF whole-body servo for Kuavo 5-W."""

    PREFIX = "whole_body_servo"

    def __init__(self, bundle, node, config: dict | None = None):
        cfg = dict(config or {})
        self.bundle = bundle
        self.node = node
        self._lock = threading.Lock()
        self._expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        self._torso_max_speed = float(cfg.get("torso_max_speed_rad_s", DEFAULT_TORSO_MAX_SPEED_RAD_S))
        self._arm_max_speed = float(cfg.get("arm_max_speed_rad_s", DEFAULT_ARM_MAX_SPEED_RAD_S))
        self._dry_run = bool(cfg.get("dry_run", False))

        ns = (getattr(bundle, "namespace", "") or "kuavo5w").strip("/")
        self._urdf_topic = str(cfg.get("urdf_topic") or f"/{ns}/whole_body_servo/urdf")
        self._urdf_pub = LatchedUrdfPublisher(
            self._urdf_topic,
            urdf_getter=self._read_runtime_urdf,
        )

        self._running = False
        self._paused = False
        self._input_topic = ""
        self._sub = None
        self._sink: ControlSink | None = None
        self._worker: threading.Thread | None = None
        self._stop_ev = threading.Event()
        self._pending_cmd: dict | None = None
        self._last_applied: list[float] | None = None
        self._bounds_cache: tuple[float, list | None, list | None] = (0.0, None, None)

    def _read_runtime_urdf(self) -> str:
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None:
            return ""
        getter = getattr(sensors, "runtime_urdf", None) or getattr(sensors, "urdf_xml", None)
        if callable(getter):
            try:
                return str(getter() or "")
            except Exception:
                return ""
        return ""

    def _get_verified_bounds(self) -> tuple[list | None, list | None]:
        now = time.monotonic()
        cached_at, leg_b, arm_b = self._bounds_cache
        if leg_b and arm_b and (now - cached_at) < BOUNDS_CACHE_TTL_S:
            return leg_b, arm_b
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None or not hasattr(sensors, "joint_bounds"):
            return None, None
        try:
            lb = sensors.joint_bounds("leg")
            ab = sensors.joint_bounds("arm")
            if lb and len(lb) == TORSO_DOF and ab and len(ab) == ARM_DOF:
                self._bounds_cache = (now, list(lb), list(ab))
                return list(lb), list(ab)
        except Exception:
            pass
        return None, None

    def _measured_q18(self) -> list[float] | None:
        sensors = getattr(self.bundle, "sensors", None)
        if sensors is None:
            return None
        jp = getattr(sensors, "joint_positions", None)
        if callable(jp):
            try:
                res = jp()
                if res and len(res[0]) >= DOF:
                    vals = [float(v) for v in res[0][:DOF]]
                    if all(math.isfinite(v) for v in vals):
                        return vals
            except Exception:
                return None
        getter = getattr(sensors, "measured_joints", None)
        if callable(getter):
            try:
                q = getter()
                if q is not None and len(q) >= DOF:
                    return [float(v) for v in q[:DOF]]
            except Exception:
                return None
        return None

    def tool(self) -> dict:
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "description": (
                "Kuavo 5-W 18-DoF 上下身统一伺服（单 ControlSink 50 Hz 原子拆分："
                "0..3 腿腰 → /lb_leg_traj，4..17 双臂 → /kuavo_arm_traj；"
                "隐式发布 latched URDF，无需 model 卡；需显式接入 control/joint 绝对话题）。"
            ),
            "topic_in": [{"format": "control/joint", "desc": "接 spatial_action_sequence 等 18-DoF 关节位置流"}],
            "topic_out": [],
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info", "pause", "resume"]},
                    "input_topic": {"type": "string", "description": "上游 control/joint 绝对话题"},
                },
                "x-resource": "whole_body",
                "x-action-params": {
                    "pause": {"params": []},
                    "resume": {"params": []},
                },
            },
        }

    def dispatch(self, action: str, args: dict | None = None) -> dict | None:
        args = dict(args or {})
        if action == "info":
            return self._info()
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._pause()
        if action == "resume":
            return self._resume()
        return None

    def _info(self) -> dict:
        self._urdf_pub.ensure_published(self.node)
        leg_b, arm_b = self._get_verified_bounds()
        limits_verified = bool(leg_b and arm_b)
        out = {
            "state": "paused" if self._paused else ("running" if self._running else "idle"),
            "running": self._running,
            "paused": self._paused,
            "dry_run": self._dry_run,
            "limits_verified": limits_verified,
            "urdf_topic": self._urdf_topic,
            "urdf_published": self._urdf_pub.published,
            "input_topic": self._input_topic or None,
        }
        if limits_verified or self._dry_run:
            out["control_interface"] = build_descriptor(
                leg_b,
                arm_b,
                expected_hz=self._expected_hz,
                torso_max_speed_rad_s=self._torso_max_speed,
                arm_max_speed_rad_s=self._arm_max_speed,
                urdf_topic=self._urdf_topic,
                dry_run=self._dry_run,
            )
        return out

    def _start(self, args: dict) -> dict:
        topic = str(args.get("input_topic") or "").strip()
        if not topic.startswith("/") or len(topic) <= 1:
            return {
                "state": "error",
                "error": "whole_body_servo requires an explicit absolute input_topic (no flying wires)",
            }
        leg_b, arm_b = self._get_verified_bounds()
        if not (leg_b and arm_b) and not self._dry_run:
            return {
                "state": "error",
                "error": "verified leg and arm joint bounds are unavailable (fail-closed)",
            }
        desc = build_descriptor(
            leg_b,
            arm_b,
            expected_hz=self._expected_hz,
            torso_max_speed_rad_s=self._torso_max_speed,
            arm_max_speed_rad_s=self._arm_max_speed,
            urdf_topic=self._urdf_topic,
            dry_run=self._dry_run,
        )
        sink = ControlSink(
            desc,
            apply=self._apply,
            on_watchdog=self._hold,
            hold_on_command_expiry=True,
            max_ttl_ms=MAX_COMMAND_TTL_MS,
            require_observation=True,
        )
        q0 = self._measured_q18()
        if q0 is not None:
            sink.rebase(q0)
        self._urdf_pub.ensure_published(self.node)

        with self._lock:
            self._input_topic = topic
            self._sink = sink
            self._running = True
            self._paused = False
            self._pending_cmd = None
            self._stop_ev.clear()
            if self.node is not None and hasattr(self.node, "create_subscription"):
                from std_msgs.msg import String
                self._sub = self.node.create_subscription(String, topic, self._on_ros_msg, _qos_best_effort())
            if self._worker is None:
                self._worker = threading.Thread(target=self._loop, name="kuavo-whole-body-servo", daemon=True)
                self._worker.start()
        return {"state": "running", "input_topic": topic, "dof": DOF, "urdf_topic": self._urdf_topic}

    def _stop(self) -> dict:
        with self._lock:
            self._running = False
            self._paused = False
            self._stop_ev.set()
            worker = self._worker
            self._worker = None
            sub = self._sub
            self._sub = None
            self._sink = None
            self._pending_cmd = None
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)
        if sub is not None and self.node is not None and hasattr(self.node, "destroy_subscription"):
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass
        return {"state": "idle"}

    def _pause(self) -> dict:
        with self._lock:
            self._paused = True
            self._pending_cmd = None
        self._hold()
        return {"state": "paused"}

    def _resume(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "error", "error": "whole_body_servo is not running"}
            q0 = self._measured_q18()
            if q0 is not None and self._sink is not None:
                self._sink.rebase(q0)
            self._paused = False
        return {"state": "running"}

    def mark_paused(self) -> None:
        with self._lock:
            self._paused = True
            self._pending_cmd = None

    def preempt(self) -> None:
        """Called by explicit `arm` or `leg` card commands to pause streaming cleanly."""
        with self._lock:
            if not self._running or self._paused:
                return
            self._paused = True
            self._pending_cmd = None
        self._hold()

    def close(self) -> None:
        self._stop()

    # ── Streaming & Hardware Apply ───────────────────────────────────────────

    def _on_ros_msg(self, msg) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            if self._running and not self._paused:
                self._pending_cmd = payload

    def submit_command(self, payload: dict):
        """Synchronous submission helper (also used by unit tests)."""
        with self._lock:
            sink = self._sink
            if not self._running or self._paused or sink is None:
                return None
        return sink.submit(payload)

    def _loop(self) -> None:
        period = 1.0 / max(10.0, self._expected_hz)
        while not self._stop_ev.wait(period):
            with self._lock:
                if not self._running or self._paused or self._sink is None:
                    continue
                sink = self._sink
                cmd = self._pending_cmd
                self._pending_cmd = None
            if cmd is not None:
                sink.submit(cmd)
            else:
                sink.tick()

    def _publish_atomic(self, values_rad: list[float]) -> None:
        if len(values_rad) != DOF:
            raise ValueError(f"expected {DOF} joint values, got {len(values_rad)}")
        leg_deg = [math.degrees(float(v)) for v in values_rad[:TORSO_DOF]]
        arm_deg = [math.degrees(float(v)) for v in values_rad[TORSO_DOF : TORSO_DOF + ARM_DOF]]
        head_deg = [math.degrees(float(v)) for v in values_rad[TORSO_DOF + ARM_DOF :]]
        self._last_applied = list(values_rad)
        if self._dry_run:
            return
        ros1 = getattr(self.bundle, "ros1", None)
        if ros1 is None:
            raise RuntimeError("ROS 1 bridge unavailable")
        # Atomic dispatch within one ControlSink tick
        ros1.publish(
            "/lb_leg_traj",
            "sensor_msgs/JointState",
            {
                "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                "name": [f"joint{i}" for i in range(1, TORSO_DOF + 1)],
                "position": leg_deg,
                "velocity": [],
                "effort": [],
            },
        )
        ros1.publish(
            "/kuavo_arm_traj",
            "sensor_msgs/JointState",
            {
                "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                "name": [f"joint{i}" for i in range(1, ARM_DOF + 1)],
                "position": arm_deg,
                "velocity": [],
                "effort": [],
            },
        )
        ros1.publish(
            "/robot_head_motion_data",
            "kuavo_msgs/robotHeadMotionData",
            {"joint_data": head_deg},
        )

    def _apply(self, values, gripper=None) -> None:
        self._publish_atomic(list(values))

    def _hold(self) -> None:
        q = self._measured_q18()
        if q is not None:
            try:
                self._publish_atomic(q)
            except Exception:
                pass
