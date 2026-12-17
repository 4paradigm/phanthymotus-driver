"""PICO 4 Ultra dual-arm teleoperation card (teleop_control) for UniX AI Panther.

Consumes standard ``motus.teleop.command/1`` input from ``/teleop/command`` on
Agent Core's isolated local DDS domain (domain 42, FastRTPS) via a spawned
bridge subprocess (matching ``base_servo.py`` and ``core_bridge.py``), solves
8-DOF per-arm DLS IK against ``resource/panther.urdf``, and streams rate-limited
joint targets to ``/dual_arm_forward_position_controller/commands`` on Panther's
robot ROS domain (domain 0, CycloneDDS) while optionally mapping left/right
controller triggers to Panther's OmniPicker grippers.
"""

from __future__ import annotations

import copy
import hashlib
import html
import json
import math
import multiprocessing as mp
import os
import queue
import secrets
import threading
import time
from collections import Counter, deque
from pathlib import Path

import numpy as np

from common.snapshot_archive import AdmittedAction, CompletionGate
from common.teleop_contract import (
    COMMAND_FORMAT,
    COMMAND_TOPIC,
    FEEDBACK_FORMAT,
    FEEDBACK_SCHEMA,
    MAX_INPUT_AGE_NS,
    STATE_TOPIC,
    binding_from_topic,
    canonical_instance,
    validate_input,
)
from teleop_kinematics import DEFAULT_URDF_PATH, PantherArmKinematics, RelativeMapping
from teleop_trajectory import JOINT_NAMES, MAX_DURATION_S, TrajectoryRecorder, list_recordings, read_recording


DEFAULT_DDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"
DEFAULT_CORE_DOMAIN_ID = 42
BUTTON_HOLD_NS = 1_000_000_000
BUTTON_GAP_NS = 300_000_000
GRIP_ENGAGE_THRESHOLD = 0.5
TELEOP_POS_TOL_M = 0.0004
# Estimated tuning values, not measured hardware limits. See README, Replay guards.
JOINT_SMOOTHING_S = 0.020
GRIPPER_DEADBAND = 0.03
GRIPPER_MIN_INTERVAL_S = 0.1
FEEDBACK_INTERVAL_S = 0.05  # 20 Hz state feedback for Canvas & PICO HUD
REPLAY_START_SPEED_RAD_S = 0.1
REPLAY_WATCHDOG_S = 0.2
REPLAY_MAX_STEP_S = 0.05
REPLAY_START_TIMEOUT_S = 120.0
REPLAY_TRACKING_RAD = 0.05
REPLAY_SETTLE_RAD = 0.01
REPLAY_TRACKING_TIMEOUT_S = 0.5


def host_clock_id() -> str:
    boot_id = Path("/proc/sys/kernel/random/boot_id")
    if boot_id.exists():
        return boot_id.read_text(encoding="utf-8").strip()
    return "unknown-boot"


def _put_latest(q, item) -> None:
    try:
        q.put_nowait(item)
        return
    except queue.Full:
        pass
    try:
        q.get_nowait()
    except queue.Empty:
        pass
    try:
        q.put_nowait(item)
    except queue.Full:
        pass


def _teleop_bus_worker(
    command_topic: str,
    state_topic: str,
    domain: int,
    profile: str,
    inbox,
    outbox,
    ready,
    closing,
) -> None:
    """Spawned Domain-42 ROS 2 worker bridging /teleop/command and /teleop/state."""
    from common import logsafe

    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(domain_id=domain)
    node = Node("panther_teleop_control_bus", enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(
        depth=16,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub = node.create_publisher(String, state_topic, qos)

    def _on_command(msg: String) -> None:
        raw = msg.data
        if not isinstance(raw, str) or len(raw.encode("utf-8")) > 65_536:
            return
        try:
            parsed = json.loads(raw)
        except (ValueError, TypeError):
            return
        if isinstance(parsed, dict):
            _put_latest(inbox, parsed)

    node.create_subscription(String, command_topic, _on_command, qos)
    ready.set()
    try:
        while not closing.is_set():
            rclpy.spin_once(node, timeout_sec=0.01)
            latest_out = None
            while True:
                try:
                    latest_out = outbox.get_nowait()
                except queue.Empty:
                    break
            if latest_out is not None:
                out_msg = String()
                out_msg.data = latest_out
                pub.publish(out_msg)
    finally:
        node.destroy_node()
        rclpy.shutdown()


class _TeleopTiming:
    """Session counters and bounded timing samples. Access under the plugin lock."""

    WINDOW = 512

    def __init__(self):
        self.samples = {key: deque(maxlen=self.WINDOW) for key in (
            "source_gap", "receive_gap", "input_gap", "input_age", "control_gap",
            "ik_cost", "output_gap",
        )}
        self.last = {}
        self.pauses = Counter()
        self.overruns = 0
        self.skipped_sequences = 0
        self.active_ticks = 0
        self.reused_input_ticks = 0
        self.unchanged_target_ticks = 0
        self.last_sequence = None

    def mark(self, key, stamp):
        previous = self.last.get(key)
        if previous is not None and stamp >= previous:
            self.samples[key].append(stamp - previous)
        self.last[key] = stamp

    def admit(self, frame, now, previous):
        # Only compare timestamps within one clock domain and connection.
        if previous is not None:
            self.skipped_sequences += frame["sequence"] - previous["sequence"] - 1
        for key, stamp in (("source_gap", frame["source_monotonic_ns"]),
                           ("receive_gap", frame["received_monotonic_ns"]),
                           ("input_gap", now)):
            if previous is None:
                self.last.pop(key, None)
            self.mark(key, stamp)
        self.samples["input_age"].append(now - frame["received_monotonic_ns"])

    def output(self, stamp, sequence, continuing, previous, current):
        self.active_ticks += 1
        if not continuing:
            self.last.pop("output_gap", None)
        else:
            if self.last_sequence == sequence:
                self.reused_input_ticks += 1
            if all(np.array_equal(current[side], previous[side]) for side in current):
                self.unchanged_target_ticks += 1
        self.last_sequence = sequence
        self.mark("output_gap", stamp)

    def snapshot(self):
        # Keep sorting off the control loop and the periodic feedback path.
        result = {
            "window_samples": self.WINDOW,
            "pause_counts": dict(self.pauses),
            "control_overrun_count": self.overruns,
            "skipped_sequences": self.skipped_sequences,
            "active_ticks": self.active_ticks,
            "reused_input_ticks": self.reused_input_ticks,
            "unchanged_target_ticks": self.unchanged_target_ticks,
        }
        for key, values in self.samples.items():
            ordered = sorted(values)
            count = len(ordered)
            result[key + "_p95_ms"] = round(ordered[math.ceil(count * 0.95) - 1] / 1e6, 3) if count else None
            result[key + "_max_ms"] = round(ordered[-1] / 1e6, 3) if count else None
            if key in ("input_gap", "control_gap", "output_gap"):
                total = sum(ordered)
                result[key[:-4] + "_rate_hz"] = round(count * 1e9 / total, 2) if total else None
        return result


class TeleopControlPlugin:
    """Panther dual-arm PICO teleoperation actuator card."""

    PREFIX = "teleop_control"
    CAPABILITIES = ("dual_arm", "gripper")

    def __init__(
        self,
        device,
        config: dict | None = None,
        *,
        urdf_path: Path | str = DEFAULT_URDF_PATH,
        clock=time.monotonic_ns,
        clock_id: str | None = None,
        use_bus: bool = True,
        notify=None,
    ):
        self.device = device
        self._cfg = dict(config or {})
        self._clock = clock
        self._clock_id = clock_id if clock_id is not None else host_clock_id()
        self._use_bus = bool(use_bus)
        self._urdf_path = Path(urdf_path)
        self._kinematics: PantherArmKinematics | None = None
        self._recording_dir = Path(self._cfg.get("data_dir", "/opt/phanthy-motus/data/panther")) / "recordings"
        self._notify = notify
        self._completion_gate = CompletionGate()

        self._mode = str(self._cfg.get("mode", "shadow"))
        self._position_scale = float(self._cfg.get("position_scale", 0.7))
        self._enable_gripper = bool(self._cfg.get("enable_gripper", True))
        raw_rate_hz = self._cfg.get("rate_hz", 50.0)
        if type(raw_rate_hz) not in (int, float) or not math.isfinite(raw_rate_hz) or float(raw_rate_hz) <= 0.0:
            raise ValueError("rate_hz must be a finite positive number")
        raw_max_speed = self._cfg.get("max_joint_speed_deg_s", 45.0)
        if type(raw_max_speed) not in (int, float) or not math.isfinite(raw_max_speed) or float(raw_max_speed) <= 0.0:
            raise ValueError("max_joint_speed_deg_s must be a finite positive number")
        self._rate_hz = float(raw_rate_hz)
        self._max_joint_speed_rad_s = math.radians(float(raw_max_speed))
        self._validate_settings(self._mode, self._position_scale, self._enable_gripper)

        self.mapping = RelativeMapping(scale=self._position_scale)
        self.instance_id = self.PREFIX
        self.server_epoch = secrets.token_hex(8)
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()

        # Domain-42 bridge subprocess handles
        self._ctx = mp.get_context("spawn")
        self._process = None
        self._inbox = None
        self._outbox = None
        self._closing = None

        # Runtime state
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._stop_event.set()
        self._binding: dict | None = None
        self._state = "idle"
        self._reason: str | None = None
        self._operator_session_id: str | None = None
        self._latest: dict | None = None
        self._input_epochs: tuple[int, int] | None = None
        self._mapping_epochs: tuple[int, int] | None = None
        self._input_sequence = -1
        self._feedback_sequence = 0
        self._applied_sequence = 0
        self._rejected_count = 0
        self._last_error: str | None = None
        self._needs_calibration = True
        self._release_seen = False
        self._buttons: dict[str, tuple[int, int, bool]] = {}
        self._last_delta: dict[str, np.ndarray] = {}
        self._cmd_q: dict[str, np.ndarray] | None = None
        self._nominal_q: dict[str, np.ndarray] | None = None
        self._last_step_ns: int | None = None
        self._timing = _TeleopTiming()
        self._last_feedback_ns = 0
        self._trigger_baseline: dict[str, float] = {}
        self._last_gripper_cmd: dict[str, tuple[float, float]] = {}
        self._preparing = False
        self._authority_reserved = False
        self._last_ik_err_m = {"left": 0.0, "right": 0.0}
        self._generation = 0
        self._recorder: TrajectoryRecorder | None = None
        self._replay: dict | None = None
        self._last_action: dict | None = None

    @staticmethod
    def _validate_settings(mode: str, position_scale: float, enable_gripper: bool) -> None:
        if mode not in ("live", "shadow"):
            raise ValueError("mode must be 'live' or 'shadow'")
        if (
            type(position_scale) not in (int, float)
            or not math.isfinite(position_scale)
            or not 0.1 <= float(position_scale) <= 1.0
        ):
            raise ValueError("position_scale must be in [0.1, 1.0]")
        if type(enable_gripper) is not bool:
            raise ValueError("enable_gripper must be a boolean")

    @property
    def live(self) -> bool:
        return self._mode == "live"

    def _build_kinematics(self) -> PantherArmKinematics:
        live_limits = self.device.teleop_joint_limits() or None
        return PantherArmKinematics(
            self._urdf_path,
            live_limits=live_limits,
            require_live_limits=True,
        )

    def _get_kinematics(self) -> PantherArmKinematics:
        if self._kinematics is None:
            self._kinematics = self._build_kinematics()
        return self._kinematics

    def get_tool(self) -> dict:
        config_props = {
            "mode": {
                "type": "string",
                "title": "Operating mode",
                "enum": ["live", "shadow"],
                "default": self._mode,
                "description": "Shadow only previews motion. Live enables teleoperation, recording and playback. Stop teleoperation before switching modes.",
                "scope": "instance",
            },
            "position_scale": {
                "type": "number",
                "title": "Position scale",
                "minimum": 0.1,
                "maximum": 1.0,
                "default": self._position_scale,
                "description": "Scale relative controller movement to gripper displacement [0.1, 1.0]",
                "scope": "instance",
                "advanced": True,
            },
            "enable_gripper": {
                "type": "boolean",
                "title": "Enable grippers",
                "default": self._enable_gripper,
                "description": "Use the left and right PICO triggers to control the corresponding Panther grippers",
                "scope": "instance",
                "advanced": True,
            },
        }
        actions = {
            "info": {"params": [], "readOnly": True},
            "config": {"params": []},
            "start": {"params": ["input_topic", "source_instance_id", "source_device_id"]},
            "stop": {"params": []},
            "record_start": {"params": [], "description": "Start recording a calibrated live session"},
            "record_stop": {"params": [], "description": "Finish recording and save the trajectory"},
            "recordings": {"params": [], "description": "List saved trajectories", "readOnly": True},
            "inspect": {"params": ["filename"], "required": ["filename"],
                        "description": "Inspect the trajectory and preview joint positions", "readOnly": True},
            "start_difference": {"params": ["filename"], "required": ["filename"],
                                 "description": "Compare current arm positions with the recorded start pose", "readOnly": True},
            "play": {"params": ["filename", "confirm"], "required": ["filename", "confirm"],
                     "description": "Playback moves both physical arms. Set confirm=true only after operator approval for this run."},
            "action_status": {"params": ["action_id"], "required": ["action_id"],
                              "description": "Check playback progress and result", "readOnly": True},
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther PICO dual-arm teleoperation. Connect teleop_device to teleop_control in Canvas. "
                "Connect the paired headset and wait for live input. Lower both arms, release both grips and hold X+A for one second to calibrate. "
                "Release the buttons and squeeze both grips to follow the controllers. After engagement, move each trigger to control its gripper. "
                "Release either grip to pause. Release both grips and hold Y+B for one second to reset calibration and return control. "
                "Recording and playback require live mode. Finish recording and release teleoperation control before playback."
            ),
            "configSchema": {
                "type": "object",
                "additionalProperties": False,
                "properties": config_props,
            },
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": list(actions),
                    },
                    "input_topic": {"type": "string"},
                    "source_instance_id": {"type": "string", "description": "Optional expected PICO card instance"},
                    "source_device_id": {"type": "string", "description": "Optional expected headset ID (requires source_instance_id)"},

                    "filename": {"type": "string", "description": "Copy the full filename from the recordings list"},
                    "confirm": {
                        "type": "boolean", "default": False, "enum": [False, True],
                        "oneOf": [{"const": False, "title": "Do not play"},
                                  {"const": True, "title": "Confirm playback on the robot"}],
                        "description": "Verify the trajectory file and clear people and obstacles from both arm and gripper paths.",
                    },
                    "action_id": {"type": "string", "description": "The action_id returned by playback"},
                },
                "x-is-dangerous": True,
                "x-completion": {"actions": ["play"], "timeout": 750},
                "x-resource": ["arm_l", "arm_r", "hand_l", "hand_r"],
                "x-action-params": actions,
            },
            "topic_in": [
                {
                    "port_id": "command",
                    "format": COMMAND_FORMAT,
                    "topic": COMMAND_TOPIC,
                }
            ],
            "topic_out": [
                {
                    "port_id": "state",
                    "format": FEEDBACK_FORMAT,
                    "topic": STATE_TOPIC,
                }
            ],
        }

    def start(self) -> None:
        """Bundle lifecycle hook (card starts only on explicit MCP start action)."""
        return None

    def stop(self) -> dict:
        """Cancel replay, end recording, and stop the teleop input session."""
        with self._lifecycle_lock:
            self._stop_event.set()
            with self._lock:
                self._generation += 1
                recorder = self._recorder
                if recorder:
                    recorder.finish()
                replay = self._replay
                if replay:
                    replay["cancel"].set()
            if replay:
                replay["thread"].join(timeout=2.0)
                with self._lock:
                    if self._replay is replay:
                        return {"state": "error", "code": "replay_stop_timeout",
                                "error": "replay is still stopping", "authority_released": False}
            thread = self._thread
            if thread is not None:
                if thread is not threading.current_thread():
                    thread.join(timeout=2.0)
                if thread.is_alive():
                    return {
                        "state": "error",
                        "code": "teleop_stop_timeout",
                        "error": "teleop_control is still stopping; retry stop before restarting",
                        "authority_released": False,
                    }
            self._thread = None
            self._stop_bus()
            with self._lock:
                self._binding = None
                self._latest = None
                self._input_epochs = None
                self._mapping_epochs = None
                self._input_sequence = -1
                self._operator_session_id = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._buttons.clear()
                self._cmd_q = None
                self._nominal_q = None
                self._last_step_ns = None
                self._state = "idle"
                self._reason = None
                if self._authority_reserved:
                    self.device.teleop_release()
                    self._authority_reserved = False
                if self._preparing:
                    return {"state": "stopping", "busy": True, "authority_released": False}
            result = {"state": "idle", "authority_released": True}
            if recorder:
                result["recording"] = recorder.wait()
            return result

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        args = args or {}
        try:
            if action == "info":
                return self.info()
            if action == "config":
                return self._configure(args)
            if action == "start":
                return self._start_session(args)
            if action == "stop":
                return self.stop()
            if action == "record_start":
                return self._record_start()
            if action == "record_stop":
                return self._record_stop()
            if action == "recordings":
                return {"recordings": list_recordings(self._recording_dir)}
            if action in ("inspect", "start_difference"):
                recording, limits = self._load_recording(args.get("filename"))
                if action == "inspect":
                    return self._inspect_recording(recording)
                current = self.device.arm_joint_positions(max_age_s=REPLAY_WATCHDOG_S)
                if current is None:
                    raise ValueError("replay_joint_feedback_unavailable")
                target = recording["frames"][0]["target_q"]
                ready = all(lo <= q <= hi for q, (lo, hi) in zip(current, limits))
                return {"ready": ready, "target_q": target, "current_q": current,
                        "joint_delta_rad": [actual - goal for actual, goal in zip(current, target)]}
            if action == "play":
                return self._play(args)
            if action == "action_status":
                with self._lock:
                    if not self._last_action or args.get("action_id") != self._last_action["action_id"]:
                        raise ValueError("unknown_action_id")
                    return copy.deepcopy(self._last_action)
            return {"state": "error", "code": "unsupported_action", "error": f"unsupported action: {action}"}
        except (ValueError, RuntimeError, OSError, OverflowError) as exc:
            return {"state": "error", "code": str(exc), "error": str(exc)}

    @property
    def teaching_directory(self):
        return self._recording_dir.parent / "skills"

    def teaching_generation(self):
        with self._lock:
            return self._generation

    def teaching_model_ready(self):
        return self._build_kinematics() is not None

    def check_teaching_replay(self, generation):
        with self._lock:
            self._check_replay_idle()
            if self._generation != generation:
                raise ValueError("replay_cancelled")

    def play_teaching(self, clip, generation, expires_at):
        return self._play({"filename": clip["filename"], "confirm": True},
                          expected_generation=generation, expected_sha256=clip["sha256"],
                          expires_at=expires_at)

    def begin_teaching_recording(self, generation, session_id):
        with self._lock:
            if generation != self._generation or session_id != self._operator_session_id:
                raise ValueError("teaching_session_changed")
            result = self._record_start()
            return result, (self._recorder, session_id)

    def finish_teaching_recording(self, ticket):
        with self._lifecycle_lock:
            with self._lock:
                if not ticket or self._recorder is not ticket[0] or self._operator_session_id not in (None, ticket[1]):
                    raise ValueError("teaching_session_changed")
                recorder = self._recorder
                recorder.finish()
                if self._operator_session_id is not None:
                    self._reset_session()
            return recorder.wait()

    def _can_record(self) -> bool:
        frame = self._latest
        return bool(self.live and not self._stop_event.is_set() and self._replay is None
                    and self._authority_reserved and self._operator_session_id and self.mapping.anchor
                    and not self._needs_calibration and self._state in ("ready", "active")
                    and frame and 0 <= self._clock() - frame["received_monotonic_ns"] <= MAX_INPUT_AGE_NS
                    and all(frame[part]["tracked"] for part in ("head_reference", "left", "right")))

    def _recording_binding(self) -> dict:
        return {"model_sha256": hashlib.sha256(self._urdf_path.read_bytes()).hexdigest()}

    @staticmethod
    def _recording_limits(kinematics):
        return tuple((joint.lower, joint.upper)
                     for side in ("left", "right") for joint in kinematics.chains[side])

    def _record_start(self) -> dict:
        with self._lock:
            if self._recorder and self._recorder.thread.is_alive():
                raise ValueError("recording_busy")
            if not self._can_record():
                raise ValueError("live_mapped_teleop_required")
            if self.device.arm_joint_positions(max_age_s=REPLAY_WATCHDOG_S) is None:
                raise ValueError("recording_joint_feedback_unavailable")
            self._recorder = TrajectoryRecorder(self._recording_dir, self._recording_binding(),
                                                self._recording_limits(self._get_kinematics()), self._clock)
            return self._recorder.status()

    def _record_stop(self) -> dict:
        with self._lock:
            recorder = self._recorder
            if not recorder:
                return {"recording": False, "complete": False, "reason": "no_recording"}
            recorder.finish()
        return recorder.wait()

    def _live_arm_limits(self):
        limits = self.device.teleop_joint_limits() or {}
        return tuple(limits.get(name) for name in JOINT_NAMES)

    def _load_recording(self, filename):
        limits = self._recording_limits(self._build_kinematics())
        return read_recording(self._recording_dir, filename, self._recording_binding(), limits), limits

    @staticmethod
    def _inspect_recording(recording):
        frames = recording["frames"]
        sampled = frames[::max(1, (len(frames) + 179) // 180)]
        if sampled[-1] is not frames[-1]:
            sampled.append(frames[-1])
        return {**{key: recording[key] for key in ("filename", "sha256", "binding", "joint_names")},
                "duration_seconds": recording["duration_ns"] / 1e9, "frames": len(frames), "complete": True,
                "preview": [{"t": pose["t_ns"] / 1e9, "kind": pose["kind"], "target_q": pose["target_q"],
                             "feedback_q": pose["feedback_q"], "grippers": pose["grippers"]} for pose in sampled]}

    def _check_replay_idle(self):
        if self._preparing:
            raise ValueError("controller_switch_pending")
        if not self.live:
            raise ValueError("live_mode_required_for_replay")
        if self._replay is not None:
            raise ValueError("replay_active")
        if self._operator_session_id is not None:
            raise ValueError("release_teleop_before_replay")
        if self._recorder and self._recorder.thread.is_alive():
            raise ValueError("recording_busy")
        if self._stop_event.is_set() and self._state != "idle":
            raise ValueError("teleop_stopping")

    def _play(self, args, *, expected_generation=None, expected_sha256=None, expires_at=None) -> dict:
        if args.get("execute") is False:
            raise ValueError("use_inspect_before_replay")
        if args.get("confirm") is not True:
            raise ValueError("replay_confirmation_required")
        with self._lock:
            self._check_replay_idle()
            generation = self._generation
        live_limits = self._live_arm_limits()
        recording, limits = self._load_recording(args.get("filename"))
        grippers = any(pose["grippers"] for pose in recording["frames"])
        with self._lifecycle_lock, self._lock:
            if generation != self._generation:
                raise ValueError("replay_cancelled")
            self._check_replay_idle()
            if expected_generation is not None and generation != expected_generation:
                raise ValueError("replay_cancelled")
            if expected_sha256 is not None and recording["sha256"] != expected_sha256:
                raise ValueError("recording_changed_record_again")
            if expires_at is not None and time.monotonic() >= expires_at:
                raise ValueError("teaching_preview_expired")
            if grippers and not self._enable_gripper:
                raise ValueError("recording_requires_gripper_enabled")
            action_id = "panther_replay_" + secrets.token_hex(8)
            replay = {"action_id": action_id, "cancel": threading.Event(), "live_limits": live_limits,
                      "grippers": grippers, "deadline": time.monotonic() + MAX_DURATION_S + 135}
            worker = threading.Thread(target=self._run_replay, args=(replay, recording, limits),
                                      name="panther_trajectory_replay", daemon=True)
            replay["thread"] = worker
            if self._notify:
                self._completion_gate.open(action_id)
            self._generation += 1  # Invalidate any earlier teaching preview.
            self._replay = replay
            try:
                worker.start()
            except RuntimeError:
                self._replay = None
                self._completion_gate.close(action_id)
                raise
            self._last_action = {"action_id": action_id, "status": "running", "phase": "moving_to_start", "result": {}}
            self._state, self._reason = "replay", "moving_to_start"
            self._latest = None
            self._buttons.clear()
            return {"state": "replay", "status": "running", "action_id": AdmittedAction(action_id)}

    def response_sent(self, action_id):
        self._completion_gate.release(action_id)

    def _wait_replay(self, replay, deadline, *, tolerance=REPLAY_TRACKING_RAD):
        # Keep checking the previous command across interpolation and hold
        # boundaries. Fresh feedback alone does not imply that the arm moved.
        lag_since = None
        while True:
            if replay["cancel"].is_set():
                raise RuntimeError("replay_cancelled")
            now = time.monotonic()
            if now > replay["deadline"]:
                raise RuntimeError("replay_timeout")
            if now - replay["checked_at"] > REPLAY_WATCHDOG_S:
                raise RuntimeError("replay_watchdog_timeout")
            if self._live_arm_limits() != replay["live_limits"]:
                raise RuntimeError("replay_joint_limits_changed")
            current = self.device.teleop_replay_positions()
            checked = time.monotonic()
            if checked - now > REPLAY_WATCHDOG_S:
                raise RuntimeError("replay_watchdog_timeout")
            replay["checked_at"] = checked
            feedback = np.asarray(current, dtype=float)
            if feedback.shape != (len(JOINT_NAMES),) or not np.isfinite(feedback).all():
                raise RuntimeError("replay_joint_feedback_unavailable")
            commanded = replay.get("commanded")
            if commanded is not None and np.max(np.abs(commanded - feedback)) > tolerance:
                if lag_since is None:
                    lag_since = checked
                if checked - lag_since >= REPLAY_TRACKING_TIMEOUT_S:
                    raise RuntimeError("replay_tracking_timeout")
                # Do not advance the command or send gripper events while lagging.
                replay["cancel"].wait(min(REPLAY_MAX_STEP_S, 1.0 / self._rate_hz))
                continue
            lag_since = None
            if checked >= deadline:
                return current
            replay["cancel"].wait(min(REPLAY_MAX_STEP_S, deadline - checked))

    def _replay_move(self, replay, current, target, last_write, speed, *, timeout_at=None):
        period = max(0.005, min(REPLAY_MAX_STEP_S, 1.0 / self._rate_hz))
        target = np.asarray(target)
        while not np.array_equal(current, target):
            self._wait_replay(replay, last_write + period)
            now = time.monotonic()
            if timeout_at is not None and now > timeout_at:
                raise RuntimeError("replay_start_timeout")
            max_step = speed * min(REPLAY_MAX_STEP_S, now - last_write)
            delta = target - current
            distance = float(np.max(np.abs(delta)))
            current = target if distance <= max_step else current + delta * (max_step / distance)
            with self._lock:
                if replay["cancel"].is_set():
                    raise RuntimeError("replay_cancelled")
                self.device.teleop_publish_arms(current.tolist())
                replay["commanded"] = current.copy()
                self._applied_sequence += 1
                last_write = time.monotonic()
        return current, last_write

    def _replay_interval(self, replay, current, last_write, start, previous, frame):
        """Subdivide only consecutive active targets, preserving holds and endpoints."""
        gap_ns = frame["t_ns"] - (previous["t_ns"] if previous else 0)
        duration = gap_ns / 1e9
        count = 1
        if (previous and previous["kind"] == frame["kind"] == "target"
                and gap_ns <= MAX_INPUT_AGE_NS):
            count = max(1, int(duration * min(200.0, self._rate_hz)))
        origin = current
        target = np.asarray(frame["target_q"])
        for index in range(1, count + 1):
            self._wait_replay(replay, start + duration * index / count)
            if frame["kind"] == "target":
                point = target if index == count else origin + (target - origin) * (index / count)
                current, last_write = self._replay_move(
                    replay, current, point, last_write, self._max_joint_speed_rad_s)
        return current, last_write

    def _run_replay(self, replay, recording, limits):
        status = "error"
        result = {"filename": recording["filename"], "sha256": recording["sha256"]}
        try:
            if replay["cancel"].is_set():
                raise RuntimeError("replay_cancelled")
            self.device.teleop_prepare(live=True, enable_gripper=replay["grippers"])
            with self._lock:
                self._authority_reserved = True
            replay["checked_at"] = time.monotonic()
            current = np.asarray(self._wait_replay(replay, replay["checked_at"]))
            if any(not lo <= q <= hi for q, (lo, hi) in zip(current, limits)):
                raise ValueError("replay_start_outside_joint_limits")

            frames = recording["frames"]
            current, last_write = self._replay_move(
                replay, current, frames[0]["target_q"], time.monotonic(),
                min(REPLAY_START_SPEED_RAD_S, self._max_joint_speed_rad_s),
                timeout_at=time.monotonic() + REPLAY_START_TIMEOUT_S,
            )
            self._wait_replay(replay, time.monotonic(), tolerance=REPLAY_SETTLE_RAD)
            with self._lock:
                self._last_action["phase"] = self._reason = "replaying"

            due, last_stamp, grippers = time.monotonic(), 0, {}
            previous = None
            for frame in frames:
                current, last_write = self._replay_interval(
                    replay, current, last_write, due, previous, frame)
                previous = frame
                due += (frame["t_ns"] - last_stamp) / 1e9
                if frame["kind"] == "target":
                    if any(grippers.get(side) != value for side, value in frame["grippers"].items()):
                        self._wait_replay(replay, time.monotonic())
                    with self._lock:
                        if replay["cancel"].is_set():
                            raise RuntimeError("replay_cancelled")
                        for side, value in frame["grippers"].items():
                            if grippers.get(side) != value:
                                self.device.teleop_publish_gripper(side, value)
                                grippers[side] = value
                # Serialize any necessary speed-limited transition without catching up.
                due = max(due, time.monotonic())
                last_stamp = frame["t_ns"]
            self._wait_replay(replay, due + (recording["duration_ns"] - last_stamp) / 1e9)
            self._wait_replay(replay, time.monotonic(), tolerance=REPLAY_SETTLE_RAD)
            status = "completed"
            result["frames"] = len(frames)
        except Exception as exc:
            status = "cancelled" if replay["cancel"].is_set() else "error"
            result["reason"] = str(exc)
        finally:
            with self._lock:
                if self._authority_reserved:
                    self.device.teleop_release()
                    self._authority_reserved = False
                if status == "completed" and replay["cancel"].is_set():
                    status = "cancelled"
                result["authority_released"] = True
                self._replay = None
                if self._binding is not None and not self._stop_event.is_set():
                    self._state, self._reason = "ready", "waiting_baseline_confirmation"
                else:
                    self._state, self._reason = "idle", None
                self._last_action = {"action_id": replay["action_id"], "status": status, "result": result}
            if self._notify and self._completion_gate.wait(replay["action_id"], 2.0):
                self._notify(replay["action_id"], status, result, self.PREFIX)

    def _configure(self, args: dict) -> dict:
        with self._lifecycle_lock:
            with self._lock:
                mode = args.get("mode", self._mode)
                scale = float(args.get("position_scale", self._position_scale))
                gripper = args.get("enable_gripper", self._enable_gripper)
                self._validate_settings(mode, scale, gripper)
                if mode != self._mode and self._state != "idle":
                    raise RuntimeError(
                        "cannot switch teleop mode while session is running; stop teleop_control first"
                    )
                if scale != self._position_scale and (self._state != "idle" or self._authority_reserved):
                    raise RuntimeError("cannot change position_scale during a session; stop teleop_control first")
                if gripper != self._enable_gripper:
                    if self._replay is not None:
                        raise ValueError("cannot change gripper settings during replay")
                    if self._recorder and self._recorder.thread.is_alive():
                        raise ValueError("cannot change gripper settings during recording")
                    if self._authority_reserved:
                        self.device.teleop_set_gripper_enabled(mode == "live" and gripper)
                    self._trigger_baseline.clear()
                    self._last_gripper_cmd.clear()
                if (mode, scale, gripper) != (self._mode, self._position_scale, self._enable_gripper):
                    self._generation += 1
                self._mode = mode
                self._position_scale = scale
                self._enable_gripper = gripper
                self.mapping.scale = scale
        return self.info()

    def _start_session(self, args: dict) -> dict:
        with self._lifecycle_lock:
            with self._lock:
                if self._preparing or self._state != "idle" or self._thread is not None:
                    return {
                        "state": "error",
                        "code": "teleop_already_started",
                        "error": "teleop_control already has a session; stop it before restarting",
                    }
            input_topic = args.get("input_topic")
            if not input_topic:
                return {
                    **self.info(),
                    "state": "error",
                    "reason": "input_topic_required",
                    "error": "No valid input topic. Connect teleop_device to teleop_control",
                }
            binding_from_topic(input_topic)
            source = (args.get("source_instance_id"), args.get("source_device_id"))
            if source != (None, None) and not all(isinstance(x, str) and x.strip() for x in source):
                raise ValueError("invalid_source_identity")
            if args.get("instance_id"):
                self.instance_id = str(args["instance_id"])

            # Validate both modes without taking hardware ownership until calibration.
            self.device.teleop_prepare(live=False, enable_gripper=False)
            self._kinematics = self._build_kinematics()

            with self._lock:
                self._generation += 1
                self._binding = {
                    "command_topic": COMMAND_TOPIC,
                    "feedback_topic": STATE_TOPIC,
                    "source_instance_id": source[0],
                    "source_device_id": source[1],
                }
                self._latest = None
                self._input_epochs = None
                self._mapping_epochs = None
                self._input_sequence = -1
                self._operator_session_id = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._buttons.clear()
                self._cmd_q = None
                self._nominal_q = None
                self._last_step_ns = None
                self._last_gripper_cmd.clear()
                self._timing = _TeleopTiming()
                self._state = "ready"
                self._reason = "waiting_baseline_confirmation"
                self._stop_event.clear()

            if self._use_bus:
                try:
                    self._start_bus()
                    thread = threading.Thread(
                        target=self._run_loop,
                        name="panther_teleop_control",
                        daemon=True,
                    )
                    thread.start()
                    self._thread = thread
                except Exception:
                    self.stop()
                    raise
            return self.info()

    def _start_bus(self) -> None:
        self._stop_bus()
        profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", DEFAULT_DDS_PROFILE)
        if not os.path.isfile(profile):
            raise RuntimeError(f"required Agent Core DDS profile is missing: {profile}")
        domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", str(DEFAULT_CORE_DOMAIN_ID)))
        self._inbox = self._ctx.Queue(maxsize=1)
        self._outbox = self._ctx.Queue(maxsize=1)
        self._closing = self._ctx.Event()
        ready = self._ctx.Event()
        self._process = self._ctx.Process(
            target=_teleop_bus_worker,
            args=(
                COMMAND_TOPIC,
                STATE_TOPIC,
                domain,
                profile,
                self._inbox,
                self._outbox,
                ready,
                self._closing,
            ),
            name="panther_teleop_bus",
            daemon=True,
        )
        self._process.start()
        if not ready.wait(timeout=5.0):
            self._stop_bus()
            raise RuntimeError("panther teleop Domain-42 bus failed to start")

    def _stop_bus(self) -> None:
        if self._closing is not None:
            self._closing.set()
        if self._process is not None:
            self._process.join(timeout=2.0)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1.0)
        self._process = None
        self._inbox = None
        self._outbox = None
        self._closing = None

    def _run_loop(self) -> None:
        period = 1.0 / max(1.0, self._rate_hz)
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            if self._inbox is not None:
                latest_msg = None
                while True:
                    try:
                        latest_msg = self._inbox.get_nowait()
                    except queue.Empty:
                        break
                if latest_msg is not None:
                    self.receive(latest_msg)
            self.step()
            now_ns = self._clock()
            if self._outbox is not None and (now_ns - self._last_feedback_ns) >= int(FEEDBACK_INTERVAL_S * 1e9):
                self._last_feedback_ns = now_ns
                fb = self.feedback()
                _put_latest(self._outbox, json.dumps(fb, ensure_ascii=False, allow_nan=False))
            elapsed = time.monotonic() - tick_start
            remaining = period - elapsed
            if remaining > 0.0:
                self._stop_event.wait(timeout=remaining)
            else:
                with self._lock:
                    self._timing.overruns += 1

    def receive(self, value: dict) -> bool:
        """Validate and admit one incoming motus.teleop.command/1 frame."""
        with self._lock:
            if self._binding is None or self._stop_event.is_set() or self._replay is not None:
                return False
            try:
                admitted_ns = self._clock()
                frame = validate_input(
                    value,
                    clock_id=self._clock_id,
                    now_ns=admitted_ns,
                    instance_id=self._binding["source_instance_id"],
                    max_age_ns=MAX_INPUT_AGE_NS,
                )
                if self._binding["source_instance_id"] is None:
                    self._binding.update(source_instance_id=frame["instance_id"],
                                         source_device_id=frame["device_id"])
                if frame["device_id"] != self._binding["source_device_id"]:
                    raise ValueError("input_binding_mismatch")
            except ValueError as exc:
                self._rejected_count += 1
                self._last_error = str(exc)
                return False

            epochs = frame["connection_epoch"], frame["space_epoch"]
            if self._input_epochs is not None and epochs < self._input_epochs:
                self._rejected_count += 1
                self._last_error = "stale_input_epoch"
                return False
            if epochs == self._input_epochs and frame["sequence"] <= self._input_sequence:
                self._rejected_count += 1
                self._last_error = "non_monotonic_sequence"
                return False

            self._timing.admit(frame, admitted_ns, self._latest if epochs == self._input_epochs else None)
            if epochs != self._input_epochs:
                self._buttons.clear()
            if self._mapping_epochs is not None and epochs != self._mapping_epochs:
                if self._recorder:
                    self._recorder.finish()
                self._mapping_epochs = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._operator_session_id = None
                self._hold("space_changed_recalibrate", admitted_ns)

            self._input_epochs = epochs
            self._input_sequence = frame["sequence"]
            self._latest = frame
            self._last_error = None
            return True

    @staticmethod
    def _combo_pressed(frame: dict, left_btn: str, right_btn: str) -> bool:
        def _is_pressed(side: str, name: str) -> bool:
            btn = frame[side].get("controls", {}).get("buttons", {}).get(name, {})
            return btn.get("available") is True and btn.get("pressed") is True

        return _is_pressed("left", left_btn) and _is_pressed("right", right_btn)

    def _button_hold_event(self, frame: dict, name: str, pressed: bool) -> bool:
        if not pressed:
            self._buttons.pop(name, None)
            return False
        stamp = int(frame["received_monotonic_ns"])
        start, last, fired = self._buttons.get(name, (stamp, stamp, False))
        if stamp - last > BUTTON_GAP_NS:
            start = stamp
        fired_now = (not fired) and (stamp - start >= BUTTON_HOLD_NS)
        self._buttons[name] = (start, stamp, fired or fired_now)
        return fired_now

    def _read_arm_joints(self) -> tuple[np.ndarray, np.ndarray] | None:
        q16 = self.device.arm_joint_positions()
        if q16 is None or len(q16) != 16:
            return None
        return np.asarray(q16[:8], dtype=np.float64), np.asarray(q16[8:16], dtype=np.float64)

    def _calibrate(self, frame: dict) -> None:
        if not (
            frame["head_reference"]["tracked"]
            and frame["left"]["tracked"]
            and frame["right"]["tracked"]
        ):
            self._state = "hold"
            self._reason = "tracking_lost"
            return
        joints = self._read_arm_joints()
        if joints is None:
            self._state = "hold"
            self._reason = "joint_state_unavailable"
            return
        kin = self._get_kinematics()
        left_q, right_q = joints
        left_pose = kin.ee_pose_7("left", left_q)
        right_pose = kin.ee_pose_7("right", right_q)
        if self._recorder:
            self._recorder.finish()
        self._generation += 1
        self.mapping.calibrate(frame, (left_pose, right_pose))
        self._mapping_epochs = frame["connection_epoch"], frame["space_epoch"]
        self._needs_calibration = False
        self._last_gripper_cmd.clear()
        self._operator_session_id = secrets.token_hex(16)
        self._cmd_q = {"left": left_q.copy(), "right": right_q.copy()}
        self._nominal_q = {"left": left_q.copy(), "right": right_q.copy()}
        self._last_step_ns = self._clock()
        self._release_seen = not (
            frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            and frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
        )
        self._state = "ready"
        self._reason = "release_buttons_then_regrip"

    def _reset_session(self) -> None:
        self._generation += 1
        if self._recorder:
            self._recorder.finish()
        self._operator_session_id = None
        self._mapping_epochs = None
        self._needs_calibration = True
        self.mapping.anchor = None
        self._cmd_q = None
        self._nominal_q = None
        self._last_step_ns = None
        self._last_gripper_cmd.clear()
        self._state = "ready"
        self._reason = "waiting_baseline_confirmation"
        if self._authority_reserved and hasattr(self.device, "teleop_release"):
            self.device.teleop_release()
        self._authority_reserved = False

    def _maybe_update_grippers(self, frame: dict) -> None:
        if not self._enable_gripper or not self.live:
            return
        now = time.monotonic()
        for side in ("left", "right"):
            target = float(min(1.0, max(0.0, frame[side]["trigger"])))
            # A resting trigger is not an open command. Each side needs its
            # own movement after engagement, resume or gripper re-enable.
            baseline = self._trigger_baseline.setdefault(side, target)
            if abs(target - baseline) < GRIPPER_DEADBAND:
                continue
            prev = self._last_gripper_cmd.get(side)
            if prev is not None:
                prev_pos, prev_t = prev
                if abs(target - prev_pos) < GRIPPER_DEADBAND or (now - prev_t) < GRIPPER_MIN_INTERVAL_S:
                    continue
            self.device.teleop_publish_gripper(side, target)
            self._last_gripper_cmd[side] = (target, now)
            self._trigger_baseline[side] = target

    def _pause_recording(self, stamp):
        if self._recorder:
            self._recorder.pause(stamp)

    def _hold(self, reason, now_ns, *, active_only=False):
        if self._state == "active":
            self._timing.pauses[reason] += 1
        if self._state == "active" or not active_only:
            self._state, self._reason = "hold", reason
        self._last_step_ns = None
        self._pause_recording(now_ns)

    def _prepare_calibration(self, generation, epochs, grippers):
        # Controller switching may block. Keep stop and input processing responsive.
        acquired = False
        try:
            self.device.teleop_prepare(live=True, enable_gripper=grippers)
            acquired = True
            with self._lock:
                frame = self._latest
                if (generation != self._generation or self._stop_event.is_set()
                        or epochs != self._input_epochs or not frame
                        or not 0 <= self._clock() - frame["received_monotonic_ns"] <= MAX_INPUT_AGE_NS
                        or not self._combo_pressed(frame, "x", "a")
                        or any(frame[k]["grip"] >= GRIP_ENGAGE_THRESHOLD for k in ("left", "right"))
                        or grippers != self._enable_gripper):
                    return
                self._calibrate(frame)
                if self._operator_session_id:
                    self._authority_reserved = True
                    acquired = False
        except (ValueError, RuntimeError, OSError) as exc:
            with self._lock:
                if generation == self._generation and not self._stop_event.is_set():
                    self._state, self._reason = "hold", "device_unavailable"
                    self._last_error = str(exc)
        finally:
            if acquired:
                self.device.teleop_release()
            with self._lock:
                self._preparing = False

    def step(self) -> None:
        request = self._step_locked()
        if request is not None:
            if self._use_bus:
                threading.Thread(target=self._prepare_calibration, args=request, daemon=True).start()
            else:
                self._prepare_calibration(*request)

    def _step_locked(self):
        """Advance teleop state machine and emit one rate-limited IK command when active."""
        with self._lock:
            if self._stop_event.is_set() or self._binding is None or self._replay is not None:
                return
            frame = self._latest
            now_ns = self._clock()
            self._timing.mark("control_gap", now_ns)
            if frame is None:
                return
            age_ns = now_ns - int(frame["received_monotonic_ns"])
            if age_ns < 0 or age_ns > MAX_INPUT_AGE_NS:
                self._hold("input_stale", now_ns, active_only=True)
                return

            both_grips = (
                frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
                and frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            )
            any_grip = (
                frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
                or frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            )

            xa_pressed = (not any_grip) and self._combo_pressed(frame, "x", "a")
            yb_pressed = (not any_grip) and self._combo_pressed(frame, "y", "b")

            if self._button_hold_event(frame, "reset", yb_pressed):
                self._reset_session()
                return
            if self._button_hold_event(frame, "confirm", xa_pressed):
                if self._preparing:
                    return
                if self.live and not self._authority_reserved:
                    if not all(frame[k]["tracked"] for k in ("head_reference", "left", "right")):
                        self._state, self._reason = "hold", "tracking_lost"
                        return
                    self._preparing = True
                    return self._generation, self._input_epochs, self._enable_gripper
                self._calibrate(frame)
                return

            if self._needs_calibration or self.mapping.anchor is None:
                return

            if not (frame["left"]["tracked"] and frame["right"]["tracked"]):
                self._hold("tracking_lost", now_ns)
                return

            if not both_grips:
                self._release_seen = True
                self._hold("operator_pause", now_ns, active_only=True)
                return

            if not self._release_seen:
                # Require operator to release grips at least once after calibration
                return

            # Active tracking: solve IK for both arms and enforce per-step speed cap
            kin = self._get_kinematics()
            if self._cmd_q is None:
                joints = self._read_arm_joints()
                if joints is None:
                    self._hold("joint_state_unavailable", now_ns)
                    return
                self._cmd_q = {"left": joints[0].copy(), "right": joints[1].copy()}
                self._nominal_q = {"left": joints[0].copy(), "right": joints[1].copy()}

            left_target, right_target = self.mapping.targets(frame)
            # Do not turn a scheduling stall into a large catch-up step.
            period_s = min(0.1, 1.0 / max(1.0, self._rate_hz))
            dt_s = period_s
            if self._state == "active" and self._last_step_ns is not None:
                dt_s = min(period_s, max(0.0, (now_ns - self._last_step_ns) / 1e9))
            max_step = self._max_joint_speed_rad_s * dt_s
            # Blend toward the current solution from the last committed target.
            # No queued samples, extrapolation, or filter state to drain on hold.
            alpha = -math.expm1(-dt_s / JOINT_SMOOTHING_S)
            ik_start = self._clock()
            next_q: dict[str, np.ndarray] = {}
            steps = {}
            for side, target in (("left", left_target), ("right", right_target)):
                q_prev = self._cmd_q[side]
                q_sol, pos_err, _ = kin.solve_ik(
                    side,
                    q_prev,
                    target,
                    q_nominal=self._nominal_q[side] if self._nominal_q else q_prev,
                    pos_tol_m=TELEOP_POS_TOL_M,
                )
                delta = np.clip(alpha * (q_sol - q_prev), -max_step, max_step)
                # Ease the first reversing step without drifting past a stationary
                # target. Never carry motion across a pause, recalibration or gap.
                previous = self._last_delta.get(side)
                if (previous is not None and self._state == "active"
                        and self._last_step_ns is not None
                        and 0 < now_ns - self._last_step_ns <= MAX_INPUT_AGE_NS):
                    delta = np.where(previous * delta < 0, alpha * delta, delta)
                next_q[side] = kin.clamp(side, q_prev + delta)
                steps[side] = next_q[side] - q_prev
                self._last_ik_err_m[side] = round(pos_err, 4)

            solved_ns = self._clock()
            self._timing.samples["ik_cost"].append(solved_ns - ik_start)
            if self._stop_event.is_set():
                return
            if not 0 <= solved_ns - frame["received_monotonic_ns"] <= MAX_INPUT_AGE_NS:
                self._hold("input_stale", solved_ns)
                return
            if self.live:
                q16 = [*next_q["left"].tolist(), *next_q["right"].tolist()]
                if self._stop_event.is_set():
                    return
                try:
                    self.device.teleop_publish_arms(q16)
                except (ValueError, RuntimeError, OSError) as exc:
                    self._last_error = str(exc)
                    self._hold("teleop_output_error", self._clock())
                    return

            self._timing.output(self._clock(), self._input_sequence, self._state == "active",
                                self._cmd_q, next_q)
            self._last_delta = steps
            self._cmd_q = next_q
            self._last_step_ns = now_ns
            if self._state != "active":
                self._trigger_baseline.clear()
            self._state, self._reason = "active", None
            self._applied_sequence += 1

            if self.live:
                try:
                    self._maybe_update_grippers(frame)
                except (ValueError, RuntimeError, OSError) as exc:
                    self._last_error = str(exc)
                if self._recorder and self._recorder.recording:
                    measured = self.device.arm_joint_positions(max_age_s=REPLAY_WATCHDOG_S)
                    self._recorder.capture(self._clock(), q16, measured,
                                           {side: value for side, (value, _) in self._last_gripper_cmd.items()})

    def input_status(self) -> dict:
        with self._lock:
            age_ms = (
                None
                if self._latest is None
                else max(0.0, (self._clock() - int(self._latest["received_monotonic_ns"])) / 1e6)
            )
            if self._binding is None:
                state, hint = "waiting_binding", "Connect teleop_device to teleop_control and start the project"
            elif self._stop_event.is_set():
                state, hint = "stopped", "Start the project in Canvas"
            elif age_ms is None:
                state, hint = "waiting_input", "Connected. Waiting for new teleop_device input"
            elif age_ms > (MAX_INPUT_AGE_NS / 1e6):
                state, hint = "input_stale", "Input timeout (>300 ms). Automatically paused"
            else:
                state, hint = "fresh", ""
            return {
                "state": state,
                "hint": hint,
                "age_ms": round(age_ms, 2) if age_ms is not None else None,
                "rejected_count": self._rejected_count,
                "last_error": self._last_error,
            }

    def feedback(self) -> dict:
        with self._lock:
            self._feedback_sequence += 1
            in_status = self.input_status()
            output_active = bool(self.live and self._state in ("active", "replay"))
            instance_id = (
                self._binding["source_instance_id"] or "teleop_device"
                if self._binding is not None
                else "teleop_device"
            )
            status_text = (
                f"Panther teleop: {self._state} / Input: {in_status['state']} | "
                f"Mode: {self._mode} / Commands: {self._applied_sequence} | "
                f"Error (m): L={self._last_ik_err_m['left']:.3f} R={self._last_ik_err_m['right']:.3f} | "
                f"Hint: {self._reason or in_status['hint'] or 'Following'}"
            )
            return {
                "schema": FEEDBACK_SCHEMA,
                "text": html.escape(status_text),
                "instance_id": instance_id,
                "control_instance_id": self.instance_id,
                "server_epoch": self.server_epoch,
                "sequence": self._feedback_sequence,
                "emitted_monotonic_ns": self._clock(),
                "clock_id": self._clock_id,
                "source_sequence": self._input_sequence,
                "connection_epoch": self._input_epochs[0] if self._input_epochs else 0,
                "space_epoch": self._input_epochs[1] if self._input_epochs else 0,
                "operator_session_id": self._operator_session_id,
                "mapping_epoch": self.mapping.epoch,
                "state": "stopping" if self._preparing and self._stop_event.is_set() else self._state,
                "reason": self._reason,
                "capabilities": list(self.CAPABILITIES),
                "input_status": in_status,
                "execution": {
                    "state": self._state,
                    "reason": self._reason,
                    "output_active": output_active,
                    "armed": bool(self._binding and not self._stop_event.is_set()),
                    "started": bool(self._operator_session_id),
                    "mode": self._mode,
                    "applied_sequence": self._applied_sequence,
                    "ik_pos_error_m": dict(self._last_ik_err_m),
                },
                "recording": self._recorder.status() if self._recorder else None,
                "replay_active": self._replay is not None,
                "receipts": [],
            }

    def info(self) -> dict:
        with self._lock:
            tool = self.get_tool()
            input_status = self.input_status()
            return {
                "state": "stopping" if self._preparing and self._stop_event.is_set() else self._state,
                "reason": self._reason,
                "mode": self._mode,
                "position_scale": self._position_scale,
                "enable_gripper": self._enable_gripper,
                "effective_config": {"mode": self._mode, "position_scale": self._position_scale,
                                     "enable_gripper": self._enable_gripper},
                "binding": copy.deepcopy(self._binding),
                "timing": self._timing.snapshot(),
                "input_status": input_status,
                "input_fresh": input_status["state"] == "fresh",
                "mapping_epoch": self.mapping.epoch,
                "operator_session_id": self._operator_session_id,
                "mapped": bool(self.mapping.anchor and not self._needs_calibration),
                "applied_sequence": self._applied_sequence,
                "ik_pos_error_m": dict(self._last_ik_err_m),
                "capabilities": list(self.CAPABILITIES),
                "can_record": self._can_record(),
                "controller_switch_pending": self._preparing,
                "authority_released": not self._authority_reserved and not self._preparing and self._replay is None,
                "recording": self._recorder.status() if self._recorder else None,
                "replay_active": self._replay is not None,
                "last_action": copy.deepcopy(self._last_action),
                "feedback": self.feedback() if self._binding else None,
                "topic_in": tool["topic_in"],
                "topic_out": tool["topic_out"],
            }
