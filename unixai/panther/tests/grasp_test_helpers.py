"""Hardware-free fixtures for Panther grasp task tests.

The fake arm servo implements the same small local-stream API used by the task
and the fake gripper is driven through the real ``PantherEefGraspPlugin``.  This
is a test double: it is never imported by the deployed driver.
"""

from __future__ import annotations

import copy
import math
import threading
import time
from pathlib import Path

import numpy as np
import yaml

from contracts import parse_joint_limits
from eef_grasp import PantherEefGraspPlugin
from gripper_model import WidthCurve
from grasp_executor import PantherGraspTaskPlugin
from right_arm_model import RightArmModel

DRIVER = Path(__file__).resolve().parents[1]
URDF_TEXT = (DRIVER / "resource" / "panther.urdf").read_text(encoding="utf-8")
DRIVER_CONFIG = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
TASK_CONFIG = yaml.safe_load((DRIVER / "grasp_config.yaml").read_text(encoding="utf-8"))
RIGHT_CAL = DRIVER_CONFIG["plugins"]["eef_grasp"]["width_calibration"]["right"]


class FakeBridge:
    def __init__(self):
        self.published = []

    def publish(self, card, payload):
        self.published.append((card, dict(payload)))


class FakePub:
    def get_subscription_count(self):
        return 1


def write_task_config(tmp_path, *, motion=None, stage=None, standoff=None, workspace=None) -> Path:
    cfg = copy.deepcopy(TASK_CONFIG)
    cfg.setdefault("motion", {}).update(motion or {})
    if stage:
        for name, values in stage.items():
            cfg.setdefault("stage_tolerances", {}).setdefault(name, {}).update(values)
    if standoff is not None:
        cfg.setdefault("approach", {})["standoff_m"] = float(standoff)
    if workspace:
        cfg.setdefault("workspace", {}).update(workspace)
    path = Path(tmp_path) / "grasp_config.test.yaml"
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


def seed_measured_q16(task_cfg: dict | None = None) -> list[float]:
    cfg = task_cfg or TASK_CONFIG
    seed = cfg["dry_run_seed"]
    left = [math.radians(v) for v in seed["left_joint_deg"]]
    right = [math.radians(v) for v in seed["right_joint_deg"]]
    return left + right


class SimGripper:
    """Position-feedback fake: holding stops at the object width, empty closes."""

    def __init__(self, object_width_mm: float = 60.0, *, empty: bool = False):
        self.curve = WidthCurve(RIGHT_CAL)
        self.hold_enabled = not bool(empty)
        self.object_position = float(self.curve.position(object_width_mm))
        self.last_command = 0.0
        self.position = 0.0
        self.effort = 0.0
        self.command_time = time.monotonic()
        self._poll = 0
        self.commands: list[tuple[str, float]] = []

    def command(self, position: float) -> None:
        self.last_command = float(position)
        self.commands.append(("right", float(position)))
        self.command_time = time.monotonic()
        self._poll = 0
        if not self.hold_enabled:
            self.position = float(position)
        elif float(position) <= self.object_position + 1e-9:
            # Opening / width-based pre-shape is not blocked by the object.
            self.position = float(position)
        else:
            # Closing towards a target narrower than the object stops at its edges.
            self.position = self.object_position
        self.effort = 0.0 if self.position < 0.3 else 0.5

    def sample(self) -> dict:
        self._poll += 1
        # Each sample is a newly received message, so settled() can observe
        # consecutive readings without having to send another command.
        received = self.command_time + self._poll * 1e-6
        return {
            "available": True,
            "fresh": True,
            "received_mono": received,
            "position": self.position,
            "effort": self.effort,
        }


class FakeGraspDevice:
    """ROS-free device double exposing the subset used by the grasp stack."""

    def __init__(self, task_cfg: dict | None = None, *, empty: bool = False):
        self._cfg = {"plugins": {"gripper": {"open_position": 0.0, "closed_position": 1.0}}}
        self._urdf = URDF_TEXT
        self._model_joint_limits = parse_joint_limits(URDF_TEXT)
        self._joint_limits = dict(self._model_joint_limits)
        self._arm_lock = threading.RLock()
        self._arm_active = None
        self._teleop_active = False
        self._teleop_grippers_owned = False
        self._bridge = FakeBridge()
        self._dual_arm_pub = FakePub()
        self._measured = seed_measured_q16(task_cfg)
        self._lift_m = 0.60
        self.fail_feedback = False
        self.jitter_rad = 0.0
        self._jitter_tick = 0
        self.gripper = SimGripper(empty=empty)
        self.published_arms: list[list[float]] = []
        self.controller_map = {
            "dual_arm_forward_position_controller": "active",
            "left_arm_joint_trajectory_position_controller": "inactive",
            "right_arm_joint_trajectory_position_controller": "inactive",
            "left_unix_gripper3_controller": "active",
            "right_unix_gripper3_controller": "active",
            "lifting_controller": "active",
        }

    def arm_joint_positions(self, *, max_age_s: float = 2.0):
        if self.fail_feedback:
            return None
        values = list(self._measured)
        if self.jitter_rad:
            self._jitter_tick += 1
            sign = 1.0 if self._jitter_tick % 2 else -1.0
            values[8] += sign * self.jitter_rad
            values[15] -= sign * self.jitter_rad
        return values

    def lifting_state(self) -> dict:
        return {
            "fresh": True,
            "name": ["body_joint"],
            "position": [self._lift_m],
            "joint_name": "body_joint",
        }

    def gripper_sample(self, side: str, *, max_age_s: float = 0.5) -> dict:
        if side != "right":
            return {"available": False, "fresh": False, "position": None, "effort": None}
        return self.gripper.sample()

    def eef_grasp_command(self, side: str, position: float) -> None:
        if side != "right":
            raise ValueError("test device only implements the right gripper")
        self.gripper.command(position)

    def robot_state(self) -> dict:
        return {
            "ready_for_motion": not self.fail_feedback,
            "not_ready_reasons": ["test feedback failure"] if self.fail_feedback else [],
        }

    def controller_states(self, max_cache_age_s: float = 2.0) -> dict[str, str]:
        return dict(self.controller_map)

    def _ensure_motion_ready(self) -> None:
        return None

    def _switch_controllers_exact(self, activate, deactivate) -> None:
        for name in deactivate:
            self.controller_map[name] = "inactive"
        for name in activate:
            self.controller_map[name] = "active"

    @staticmethod
    def _require_states(states, expected) -> None:
        failures = [f"{name}={states.get(name)!r}, expected {state!r}"
                    for name, state in expected.items() if states.get(name) != state]
        if failures:
            raise RuntimeError("controller readiness failed: " + "; ".join(failures))

    def _publish_arm_positions(self, positions) -> None:
        self.published_arms.append([float(v) for v in positions])
        self._measured = [float(v) for v in positions]


class FakeArmServo:
    """Synchronous local-stream double; optionally adds lag/offset/jitter."""

    def __init__(self, device: FakeGraspDevice, *, dry_run: bool = True):
        self.device = device
        self._dry_run = bool(dry_run)
        self._running = False
        self._paused = False
        self._local_mode = False
        self.error = ""
        self.submitted: list[list[float]] = []
        self.lag_alpha = 1.0
        self.deadband_rad = 0.0
        self.error_vector = [0.0] * 8
        self.start_calls = 0
        self.stop_calls = 0
        self.arm_speed = None
        self.max_accel_rad_s2 = None

    def _info(self) -> dict:
        state = "idle"
        if self._running:
            state = "paused" if self._paused else "running"
        info = {
            "state": state,
            "dry_run": self._dry_run,
            "local_mode": self._local_mode,
            "error": self.error,
            "held_pose": None if not self._running else list(self.device._measured),
        }
        if self.arm_speed is not None:
            info["arm_speed"] = float(self.arm_speed)
        if self.max_accel_rad_s2 is not None:
            info["max_accel_rad_s2"] = float(self.max_accel_rad_s2)
        return info

    def start_local(self, *, dry_run=None) -> dict:
        if self._running:
            raise RuntimeError("arm_servo is already running")
        if dry_run is not None:
            self._dry_run = bool(dry_run)
        if not self._dry_run:
            if getattr(self.device, "_arm_active", None) is not None:
                raise RuntimeError("arm_control motion is active")
            if getattr(self.device, "_teleop_active", False):
                raise RuntimeError("teleop_control is active")
            if self.device.arm_joint_positions(max_age_s=0.5) is None:
                raise RuntimeError("fresh joint feedback required")
        self.start_calls += 1
        self._running = True
        self._paused = False
        self._local_mode = True
        return self._info()

    def submit_local(self, values, *, ttl_ms: float = 150.0) -> dict:
        if not self._running or not self._local_mode:
            raise RuntimeError("local arm_servo stream is not running")
        if self._paused:
            raise RuntimeError("local arm_servo stream is paused")
        if len(values) != 16:
            raise ValueError("expected 16 values")
        target = [float(v) for v in values]
        self.submitted.append(target)
        if not self._dry_run:
            current = np.asarray(self.device._measured, dtype=np.float64)
            wanted = np.asarray(target, dtype=np.float64)
            delta = wanted - current
            if self.deadband_rad > 0.0:
                delta = np.where(np.abs(delta) < float(self.deadband_rad), 0.0, delta)
            next_q = current + float(self.lag_alpha) * delta
            next_q[:8] = wanted[:8]
            next_q[8:] = next_q[8:] + np.asarray(self.error_vector, dtype=np.float64)
            self.device._measured = [float(v) for v in next_q]
        return {"verdict": "applied", "reason": "", "applied": True, "warnings": []}

    def stop_local(self) -> dict:
        self.stop_calls += 1
        self._running = False
        self._paused = False
        self._local_mode = False
        return self._info()

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        args = dict(args or {})
        if action == "config":
            if self._running or self._paused:
                return {"state": "error", "error": "stop arm_servo before changing configuration"}
            dry = args.get("dry_run")
            if type(dry) is not bool:
                return {"state": "error", "error": "dry_run must be boolean"}
            self._dry_run = dry
            return {"status": "ok", **self._info()}
        if action == "info":
            return self._info()
        if action == "stop":
            return self.stop_local()
        return {"state": "error", "error": f"unsupported fake action {action}"}


def build_stack(tmp_path, *, motion=None, stage=None, standoff=None, empty=False,
                urdf_text: str | None = None, task_cfg_overrides=None):
    """Build a task + actual eef plugin + fake arm-stream stack."""
    path = write_task_config(tmp_path, motion=motion, stage=stage, standoff=standoff)
    task_cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    device = FakeGraspDevice(task_cfg, empty=empty)
    if urdf_text is not None:
        device._urdf = urdf_text
    arm = FakeArmServo(device, dry_run=True)
    eef_cfg = copy.deepcopy(DRIVER_CONFIG["plugins"]["eef_grasp"])
    eef_cfg["dry_run"] = True
    eef_cfg["settle_timeout_s"] = 0.15
    eef_cfg["preshape_timeout_s"] = 0.15
    eef_cfg["poll_interval_s"] = 0.001
    eef_cfg["check_settle_s"] = 0.05
    eef = PantherEefGraspPlugin(device, eef_cfg, "unixai_panther")
    task = PantherGraspTaskPlugin(
        device,
        {"dry_run": True, "task_config": str(path)},
        namespace="unixai_panther",
        arm_servo=arm,
        eef_grasp=eef,
    )
    return task, device, arm, eef


def target_from_seed(task_cfg: dict | None = None) -> tuple[float, float, float]:
    cfg = task_cfg or TASK_CONFIG
    q = seed_measured_q16(cfg)[8:16]
    model = RightArmModel(URDF_TEXT, body_lift_m=0.60)
    pose = model.pose7(q)
    return pose[0], pose[1], pose[2]


FAST_MOTION = {
    "control_hz": 100.0,
    "max_joint_speed_rad_s": 2.0,
    "max_joint_accel_rad_s2": 20.0,
    "settle_hold_s": 0.02,
    "feedback_loss_grace_s": 0.05,
    "stall_time_s": 0.20,
    "stall_grace_s": 0.02,
}
