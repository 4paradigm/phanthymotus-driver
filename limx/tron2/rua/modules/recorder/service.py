"""Core VLA RecorderService coordinating RGBD/telemetry bridge, robot controller, and rosbag2 ZIP storage."""

from __future__ import annotations

from collections import Counter
import io
import json
import logging
import math
from pathlib import Path
import re
import threading
import time
from typing import Any, Dict, List, Optional
import zipfile
import zlib

import numpy as np

from ...core import atomic_write_json
from .bag_writer import EpisodeBagWriter
from .cdr import encode_cdr_compressed_image, encode_cdr_string
from .contract import (
    CAMERA_FRAME_IDS,
    CAMERA_TOPIC_MAP,
    DEPTH_BYTES,
    DEPTH_HEIGHT,
    DEPTH_MSG_FORMAT,
    DEPTH_WIDTH,
    JOINT_NAME_TO_16_INDEX,
    RGB_MSG_FORMAT,
    TARGET_HZ,
    TOPIC_ACTION_EEF,
    TOPIC_ACTION_JOINTS,
    TOPIC_STATE_EEF,
    TOPIC_STATE_JOINTS,
    assemble_18d,
    build_action_eef_doc,
    build_action_joints_doc,
    build_state_eef_doc,
    build_state_joints_doc,
    clamp_gripper_norm,
    raw_gripper_to_norm,
    reorder_ros_joints_to_16,
)
from .validator import validate_record_zip

LOG = logging.getLogger("rua.recorder.service")
SAFE_RECORD_RE = re.compile(r"^record-[A-Za-z0-9_-]+\.zip$")

# Both joint streams are published at 100 Hz and packed by the bridge at 30 Hz.
# A quarter second without an update spans >3 recorder ticks.
JOINT_STALE_NS = 250_000_000
JOINT_STREAMS = ("joint_states", "joint_command")
TELEMETRY_STREAMS = (
    *JOINT_STREAMS,
    "gripper_state",
    "left_ee_pose",
    "right_ee_pose",
    "left_ee_pose_cmd",
    "right_ee_pose_cmd",
)


class RecorderError(ValueError):
    def __init__(self, message: str, *, code: str = "recorder_error", http_status: int = 400) -> None:
        super().__init__(message)
        self.code = code
        self.http_status = http_status


def _timestamp(value: Any) -> Optional[int]:
    return value if type(value) is int and value > 0 else None


def _source_times(tel: Dict[str, Any]) -> Dict[str, Any]:
    """Preserve raw ROS clocks. Only recv_ns and bridge_ts_ns share a clock."""
    times = {}
    for key in TELEMETRY_STREAMS:
        msg = tel.get(key)
        if isinstance(msg, dict):
            times[key] = {field: _timestamp(msg.get(field)) for field in ("stamp_ns", "recv_ns")}
    return {"bridge_ts_ns": _timestamp(tel.get("bridge_ts_ns")), "streams": times}


def _telemetry_report(events, start_ns: int, end_ns: int, arm: str) -> Dict[str, Any]:
    """Summarize just the retained window, including failed 15 Hz ticks."""
    errors, flags, sources = Counter(), Counter(), Counter()
    last_recv, last_change, last_stamp, max_age_ns, max_stall_ns = {}, {}, {}, {}, {}
    frames = moving = 0
    max_tracking_error = 0.0
    for t, sample in events:
        if not start_ns <= t <= end_ns:
            continue
        if "error" in sample:
            errors[sample["error"]] += 1
            continue
        frames += 1
        moving += int(sample["moving"])
        if sample["moving"]:
            max_tracking_error = max(max_tracking_error, sample["tracking_error_rad"][arm])
        flags.update(sample["flags"])
        for key, value in sample["sources"].items():
            sources[f"{key}:{value}"] += 1
        if sample["moving"] and sample["action_source"] == "tron2_rua_movep_ik":
            if sample["sources"][f"{arm}_eef"] == "measured_hold":
                errors["missing_movep_target"] += 1
        if sample["moving"] and sample["action_source"] == "tron2_rua_gripper":
            if sample["sources"][f"{arm}_gripper"] == "measured_hold":
                errors["missing_gripper_target"] += 1
        bridge_ns = sample["bridge_ts_ns"]
        for key, row in sample["streams"].items():
            stamp, recv = row["stamp_ns"], row["recv_ns"]
            if stamp is None:
                flags[f"{key}.no_header_stamp"] += 1
            elif stamp <= last_stamp.get(key, 0):
                flags[f"{key}.header_not_advancing"] += 1
            if stamp:
                last_stamp[key] = stamp
            if recv is None or bridge_ns is None:
                flags[f"{key}.no_bridge_age"] += 1
            if recv is None:
                continue
            if recv != last_recv.get(key):
                last_change[key] = t
                last_recv[key] = recv
            else:
                flags[f"{key}.repeated_receive"] += 1
            stall = t - last_change[key]
            max_stall_ns[key] = max(max_stall_ns.get(key, 0), stall)
            age = bridge_ns - recv if bridge_ns else 0
            if bridge_ns:
                max_age_ns[key] = max(max_age_ns.get(key, 0), age)
            if max(stall, age) > JOINT_STALE_NS:
                # Low-rate gripper and pose data can legitimately hold.
                bucket = errors if key in JOINT_STREAMS else flags
                bucket[f"{key}.stale"] += 1
    if not moving:
        errors["no_moving_samples"] += 1
    elif max_tracking_error == 0.0:
        flags["joint_command.matches_all_measured_positions"] += 1
    return dict(
        passed=not errors,
        frames=frames,
        moving_frames=moving,
        errors=dict(errors),
        flags=dict(flags),
        sources=dict(sources),
        max_moving_tracking_error_rad=max_tracking_error,
        joint_stale_limit_ns=JOINT_STALE_NS,
        max_bridge_age_ns=max_age_ns,
        max_unchanged_receive_ns=max_stall_ns,
    )


def render_depth_preview_png(depth_zlib: bytes) -> bytes:
    """Render a compressed 480x640 u16 mm depth frame into a lightweight false-color PNG for UI preview."""
    from PIL import Image

    raw = zlib.decompress(depth_zlib)
    if len(raw) != DEPTH_BYTES:
        raise ValueError(f"Unexpected depth byte size: {len(raw)}")
    arr = np.frombuffer(raw, dtype="<u2").reshape((DEPTH_HEIGHT, DEPTH_WIDTH))
    valid = (arr > 0) & (arr < 65535)
    # Clip visual range to 150 mm .. 1800 mm (tabletop manipulation working range).
    clipped = np.clip(arr.astype(np.float32), 150.0, 1800.0)
    norm = (clipped - 150.0) / (1800.0 - 150.0)  # 0 (close) -> 1 (far)
    r = np.clip(1.5 - np.abs(norm * 2.0 - 0.35) * 1.8, 0.0, 1.0)
    g = np.clip(1.3 - np.abs(norm * 2.0 - 1.0) * 1.5, 0.0, 1.0)
    b = np.clip(1.5 - np.abs(norm * 2.0 - 1.75) * 1.8, 0.0, 1.0)
    rgb = np.zeros((DEPTH_HEIGHT, DEPTH_WIDTH, 3), dtype=np.uint8)
    rgb[..., 0] = np.where(valid, (r * 255).astype(np.uint8), 18)
    rgb[..., 1] = np.where(valid, (g * 255).astype(np.uint8), 24)
    rgb[..., 2] = np.where(valid, (b * 255).astype(np.uint8), 38)

    img = Image.fromarray(rgb).resize((320, 240), Image.Resampling.NEAREST)
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=False)
    return buf.getvalue()


class RecorderService:
    """Manages VLA 15 Hz 10-topic recording, real-time monitoring, validation, and archive storage."""

    def __init__(self, data_dir: Path, controller: Any, bridge: Any) -> None:
        self.controller = controller
        self.bridge = bridge
        self.data_dir = Path(data_dir)
        self.tmp_dir = self.data_dir / ".tmp"
        self.index_path = self.data_dir / "index.json"
        self._saving = False
        self._lock = threading.RLock()
        self._writer: Optional[EpisodeBagWriter] = None
        self._ticker_stop = threading.Event()
        self._ticker_thread: Optional[threading.Thread] = None
        self._telemetry_events: Optional[List[tuple[int, dict]]] = None
        self._action_seq = 0
        self._phase_counts: Dict[str, int] = {"moving": 0, "settling": 0, "idle": 0}
        self._last_saved: Optional[Dict[str, Any]] = None
        self._index: Dict[str, Dict[str, Any]] = {}

    def start(self) -> None:
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.tmp_dir.mkdir(parents=True, exist_ok=True)
        self._load_index()

    def stop(self) -> None:
        # The robot module owns the shared bridge connection and its lifetime.
        with self._lock:
            if self._writer is not None:
                self._discard_locked()

    # ── Index Persistence ─────────────────────────────────────────────────────

    def _load_index(self) -> None:
        if not self.index_path.is_file():
            self._index = {}
            return
        try:
            raw = json.loads(self.index_path.read_text(encoding="utf-8"))
            self._index = raw if isinstance(raw, dict) else {}
        except Exception:
            self._index = {}

    def _save_index(self) -> None:
        atomic_write_json(self.index_path, self._index)

    # ── Telemetry + Action State Synthesis (15 Hz Loop) ───────────────────────

    def _read_robot_kinematics_and_action(self, *, automatic: bool = False) -> Optional[Dict[str, Any]]:
        """Combine bridge 100 Hz telemetry (preferred) + controller phase/authoritative targets."""
        controller = self.controller
        action_snap = (
            controller.get_action_state_snapshot()
            if controller is not None and hasattr(controller, "get_action_state_snapshot")
            else {
                "phase": "idle",
                "motion_active": False,
                "action_source": "tron2_rua_hold",
                "active_action": None,
                "commanded_eef_poses": {"left": None, "right": None},
                "commanded_gripper_norm": {"left": None, "right": None},
                "commanded_joints_rad": None,
            }
        )

        tel = (
            self.bridge.get_latest_telemetry(max_age_s=JOINT_STALE_NS / 1e9 if automatic else 2.0)
            if self.bridge is not None
            else None
        )
        q16_meas: Optional[List[float]] = None
        dq16_meas: Optional[List[float]] = None
        tau16_meas: Optional[List[float]] = None
        q16_cmd: Optional[List[float]] = None
        left_grip_meas: Optional[float] = None
        right_grip_meas: Optional[float] = None
        left_grip_vel = 0.0
        right_grip_vel = 0.0
        left_grip_eff = 0.0
        right_grip_eff = 0.0
        left_eef_meas: Optional[List[float]] = None
        right_eef_meas: Optional[List[float]] = None
        left_eef_cmd_ros: Optional[List[float]] = None
        right_eef_cmd_ros: Optional[List[float]] = None
        telemetry_source = "tron2_ros2_sdk"
        flags: List[str] = []

        if isinstance(tel, dict):
            js = tel.get("joint_states")
            if isinstance(js, dict):
                q16_meas = reorder_ros_joints_to_16(js.get("name"), js.get("position"))
                dq16_meas = reorder_ros_joints_to_16(js.get("name"), js.get("velocity"))
                tau16_meas = reorder_ros_joints_to_16(js.get("name"), js.get("effort"))
            jc = tel.get("joint_command")
            if isinstance(jc, dict):
                q16_cmd = reorder_ros_joints_to_16(jc.get("name"), jc.get("position"))
            gs = tel.get("gripper_state")
            if isinstance(gs, dict) and isinstance(gs.get("position"), list) and len(gs["position"]) >= 2:
                if automatic and not all(math.isfinite(v) for v in gs["position"][:2]):
                    raise RecorderError("夹爪状态非有限值", code="invalid_gripper_state")
                left_grip_meas = raw_gripper_to_norm(gs["position"][0])
                right_grip_meas = raw_gripper_to_norm(gs["position"][1])
                if isinstance(gs.get("velocity"), list) and len(gs["velocity"]) >= 2:
                    left_grip_vel, right_grip_vel = float(gs["velocity"][0]), float(gs["velocity"][1])
                if isinstance(gs.get("effort"), list) and len(gs["effort"]) >= 2:
                    left_grip_eff, right_grip_eff = float(gs["effort"][0]), float(gs["effort"][1])
            for key, target_name in (
                ("left_ee_pose", "left_eef_meas"),
                ("right_ee_pose", "right_eef_meas"),
                ("left_ee_pose_cmd", "left_eef_cmd_ros"),
                ("right_ee_pose_cmd", "right_eef_cmd_ros"),
            ):
                entry = tel.get(key)
                if isinstance(entry, dict) and isinstance(entry.get("pose"), list) and len(entry["pose"]) == 7:
                    vals = [float(v) for v in entry["pose"]]
                    if target_name == "left_eef_meas":
                        left_eef_meas = vals
                    elif target_name == "right_eef_meas":
                        right_eef_meas = vals
                    elif target_name == "left_eef_cmd_ros":
                        left_eef_cmd_ros = vals
                    elif target_name == "right_eef_cmd_ros":
                        right_eef_cmd_ros = vals

        if automatic:
            # Never substitute measured positions or a planned endpoint for the
            # instantaneous firmware IK target. A skipped tick is retained as a
            # validation failure if it falls inside the final motion window.
            for key, vector in zip(JOINT_STREAMS, (q16_meas, q16_cmd)):
                if vector is None or not isinstance(tel, dict) or not isinstance(tel.get(key), dict):
                    raise RecorderError(f"缺少有效的 /{key}", code=f"missing_{key}")
                msg = tel[key]
                names = msg.get("name") or []
                indices = [JOINT_NAME_TO_16_INDEX.get(n) for n in names]
                if set(indices) != set(range(16)) or len(names) != 16:
                    flags.append(f"{key}.unverified_order")
            if left_grip_meas is None or right_grip_meas is None:
                raise RecorderError("缺少夹爪实测开度", code="missing_gripper_state")
            if left_eef_meas is None or right_eef_meas is None:
                raise RecorderError("缺少双臂实测末端位姿", code="missing_eef_state")
        # Preserve the manual recorder's compatibility with WS-only telemetry.
        elif controller is not None and hasattr(controller, "transport"):
            tr = controller.transport
            if q16_meas is None and isinstance(tr.joints, dict) and len(tr.joints.get("q") or []) >= 16:
                q16_meas = [float(v) for v in tr.joints["q"][:16]]
                dq16_meas = [float(v) for v in (tr.joints.get("dq") or [0.0] * 16)[:16]]
                tau16_meas = [float(v) for v in (tr.joints.get("tau") or [0.0] * 16)[:16]]
                telemetry_source = "tron2_ws_fallback"
            if (left_grip_meas is None or right_grip_meas is None) and isinstance(tr.grippers, dict):
                lg = (tr.grippers.get("left") or {}).get("opening_raw")
                rg = (tr.grippers.get("right") or {}).get("opening_raw")
                if lg is not None:
                    left_grip_meas = raw_gripper_to_norm(lg)
                if rg is not None:
                    right_grip_meas = raw_gripper_to_norm(rg)
            if left_eef_meas is None and isinstance(tr.poses, dict) and tr.poses.get("left"):
                left_eef_meas = [float(v) for v in tr.poses["left"]]
            if right_eef_meas is None and isinstance(tr.poses, dict) and tr.poses.get("right"):
                right_eef_meas = [float(v) for v in tr.poses["right"]]

        if q16_meas is None or left_eef_meas is None or right_eef_meas is None:
            return None

        l_grip_m = clamp_gripper_norm(left_grip_meas if left_grip_meas is not None else 0.0)
        r_grip_m = clamp_gripper_norm(right_grip_meas if right_grip_meas is not None else 0.0)

        # Authoritative gripper command target: controller commanded target.
        cmd_grip_map = action_snap.get("commanded_gripper_norm") or {}
        l_grip_cmd = clamp_gripper_norm(cmd_grip_map["left"]) if cmd_grip_map.get("left") is not None else l_grip_m
        r_grip_cmd = clamp_gripper_norm(cmd_grip_map["right"]) if cmd_grip_map.get("right") is not None else r_grip_m

        # 16-axis desired joint target: /joint_command (firmware IK q_cmd) preferred, fallback to controller/measured.
        if q16_cmd is None:
            ctrl_j = action_snap.get("commanded_joints_rad")
            q16_cmd = list(ctrl_j[:16]) if (isinstance(ctrl_j, list) and len(ctrl_j) >= 16) else list(q16_meas)

        # Dual EEF desired target: active MoveP command preferred, else /ee_pose_cmd, else measured.
        cmd_eef_map = action_snap.get("commanded_eef_poses") or {}
        phase = str(action_snap.get("phase") or "idle")
        motion_active = bool(action_snap.get("motion_active", False))
        use_ctrl_eef = phase in ("moving", "settling") and (
            not automatic or action_snap.get("action_source") == "tron2_rua_movep_ik"
        )
        left_eef_cmd = (
            list(cmd_eef_map["left"])
            if (use_ctrl_eef and cmd_eef_map.get("left") is not None)
            else (left_eef_cmd_ros if left_eef_cmd_ros is not None else list(left_eef_meas))
        )
        right_eef_cmd = (
            list(cmd_eef_map["right"])
            if (use_ctrl_eef and cmd_eef_map.get("right") is not None)
            else (right_eef_cmd_ros if right_eef_cmd_ros is not None else list(right_eef_meas))
        )

        values_state_18 = assemble_18d(q16_meas, l_grip_m, r_grip_m)
        values_action_18 = assemble_18d(q16_cmd, l_grip_cmd, r_grip_cmd)
        velocities_18 = (
            [*dq16_meas[:7], left_grip_vel, *dq16_meas[7:14], right_grip_vel, dq16_meas[14], dq16_meas[15]]
            if dq16_meas is not None
            else None
        )
        efforts_18 = (
            [*tau16_meas[:7], left_grip_eff, *tau16_meas[7:14], right_grip_eff, tau16_meas[14], tau16_meas[15]]
            if tau16_meas is not None
            else None
        )

        evidence = None
        if automatic:
            assert isinstance(tel, dict)
            sources = {"state_joints": "/joint_states", "action_joints": "/joint_command"}
            for side, ros_cmd, pose, target in (
                ("left", left_eef_cmd_ros, left_eef_meas, left_eef_cmd),
                ("right", right_eef_cmd_ros, right_eef_meas, right_eef_cmd),
            ):
                if any(math.hypot(*p[3:]) < 1e-9 for p in (pose, target)):
                    raise RecorderError("末端位姿四元数无效", code="invalid_eef_quaternion")
                if use_ctrl_eef and cmd_eef_map.get(side) is not None:
                    sources[f"{side}_eef"] = "request_movep"
                elif ros_cmd is not None:
                    sources[f"{side}_eef"] = f"/{side}_arm/ee_pose_cmd"
                else:
                    sources[f"{side}_eef"] = "measured_hold"
                grip = cmd_grip_map.get(side)
                if grip is not None and not (0 <= grip <= 1):
                    raise RecorderError("夹爪指令无效", code="invalid_gripper_target")
                sources[f"{side}_gripper"] = "controller" if grip is not None else "measured_hold"
            delta = [abs(a - b) for a, b in zip(q16_meas, q16_cmd)]
            evidence = dict(
                _source_times(tel),
                sources=sources,
                flags=flags,
                moving=motion_active,
                tracking_error_rad={"left": max(delta[:7]), "right": max(delta[7:14])},
                action_source=action_snap.get("action_source"),
            )
        return {
            "evidence": evidence,
            "telemetry_source": telemetry_source,
            "action_source": str(action_snap.get("action_source") or "tron2_rua_movep_ik"),
            "motion_active": motion_active,
            "phase": phase,
            "values_state_18": values_state_18,
            "values_action_18": values_action_18,
            "velocities_18": velocities_18,
            "efforts_18": efforts_18,
            "left_eef_meas": left_eef_meas,
            "right_eef_meas": right_eef_meas,
            "left_eef_cmd": left_eef_cmd,
            "right_eef_cmd": right_eef_cmd,
            "left_grip_meas": l_grip_m,
            "right_grip_meas": r_grip_m,
            "left_grip_cmd": l_grip_cmd,
            "right_grip_cmd": r_grip_cmd,
        }

    # ── Camera Pair & 15 Hz Action-States Writers ─────────────────────────────

    def _on_camera_pair(
        self,
        cam_name: str,
        rgb_stamp_ns: int,
        depth_stamp_ns: int,
        _rgb_w: int,
        _rgb_h: int,
        rgb_jpeg: bytes,
        depth_zlib: bytes,
        recv_ns: int,
    ) -> None:
        writer = self._writer
        if writer is None:
            return
        topics = CAMERA_TOPIC_MAP.get(cam_name)
        frame_ids = CAMERA_FRAME_IDS.get(cam_name)
        if topics is None or frame_ids is None:
            return
        rgb_topic, depth_topic = topics
        rgb_frame_id, depth_frame_id = frame_ids

        # Use RealSense header stamps inside CompressedImage.header, and paired recorder_receive_unix_ns in bag_0.db3.
        r_sec, r_nsec = divmod(rgb_stamp_ns if rgb_stamp_ns > 0 else recv_ns, 1_000_000_000)
        d_sec, d_nsec = divmod(depth_stamp_ns if depth_stamp_ns > 0 else recv_ns, 1_000_000_000)

        rgb_cdr = encode_cdr_compressed_image(
            sec=r_sec,
            nanosec=r_nsec,
            frame_id=rgb_frame_id,
            fmt=RGB_MSG_FORMAT,
            data=rgb_jpeg,
        )
        depth_cdr = encode_cdr_compressed_image(
            sec=d_sec,
            nanosec=d_nsec,
            frame_id=depth_frame_id,
            fmt=DEPTH_MSG_FORMAT,
            data=depth_zlib,
        )
        # Same receive timestamp for paired RGB & Depth from the same frame bundle.
        writer.write(rgb_topic, recv_ns, rgb_cdr)
        writer.write(depth_topic, recv_ns, depth_cdr)

    def _action_states_15hz_loop(self, writer: EpisodeBagWriter) -> None:
        period = 1.0 / TARGET_HZ
        next_t = time.monotonic()
        events = self._telemetry_events
        while not self._ticker_stop.is_set():
            now_ns = None
            try:
                snap = self._read_robot_kinematics_and_action(automatic=events is not None)
                if snap is not None:
                    now_ns = time.time_ns()
                    obs_ms = now_ns // 1_000_000
                    self._action_seq += 1
                    seq = self._action_seq
                    phase = snap["phase"]
                    if phase in self._phase_counts:
                        self._phase_counts[phase] += 1

                    sj_doc = build_state_joints_doc(
                        stamp_ms=obs_ms,
                        values_18=snap["values_state_18"],
                        velocities_18=snap["velocities_18"],
                        efforts_18=snap["efforts_18"],
                        telemetry_source=snap["telemetry_source"],
                        motion_active=snap["motion_active"],
                        phase=phase,
                    )
                    aj_doc = build_action_joints_doc(
                        seq=seq,
                        stamp_ms=obs_ms,
                        obs_stamp_ms=obs_ms,
                        values_18=snap["values_action_18"],
                        action_source=snap["action_source"],
                        telemetry_source=snap["telemetry_source"],
                        motion_active=snap["motion_active"],
                        phase=phase,
                    )
                    se_doc = build_state_eef_doc(
                        stamp_ms=obs_ms,
                        left_pose=snap["left_eef_meas"],
                        left_gripper=snap["left_grip_meas"],
                        right_pose=snap["right_eef_meas"],
                        right_gripper=snap["right_grip_meas"],
                        telemetry_source=snap["telemetry_source"],
                        motion_active=snap["motion_active"],
                        phase=phase,
                    )
                    ae_doc = build_action_eef_doc(
                        seq=seq,
                        stamp_ms=obs_ms,
                        obs_stamp_ms=obs_ms,
                        left_pose=snap["left_eef_cmd"],
                        left_gripper=snap["left_grip_cmd"],
                        right_pose=snap["right_eef_cmd"],
                        right_gripper=snap["right_grip_cmd"],
                        action_source="tron2_rua_eef",
                        telemetry_source=snap["telemetry_source"],
                        motion_active=snap["motion_active"],
                        phase=phase,
                    )
                    if events is not None:
                        # One provenance record per synchronized quartet. Its
                        # timestamp is shared by all four rosbag messages.
                        aj_doc["telemetry"] = snap["evidence"]
                    writer.write(TOPIC_STATE_JOINTS, now_ns, encode_cdr_string(json.dumps(sj_doc, separators=(",", ":"))))
                    writer.write(TOPIC_ACTION_JOINTS, now_ns, encode_cdr_string(json.dumps(aj_doc, separators=(",", ":"))))
                    writer.write(TOPIC_STATE_EEF, now_ns, encode_cdr_string(json.dumps(se_doc, separators=(",", ":"))))
                    writer.write(TOPIC_ACTION_EEF, now_ns, encode_cdr_string(json.dumps(ae_doc, separators=(",", ":"))))
                    if events is not None:
                        events.append((now_ns, snap["evidence"]))
            except Exception as exc:
                if events is not None:
                    code = exc.code if isinstance(exc, RecorderError) else "sampling_error"
                    events.append((now_ns or time.time_ns(), {"error": code}))
                LOG.warning("15 Hz action_states tick error: %s", exc)

            next_t += period
            now = time.monotonic()
            if next_t < now - period:
                next_t = now
            sleep_s = next_t - now
            if sleep_s > 0:
                self._ticker_stop.wait(sleep_s)

    # ── Recording Lifecycle API ───────────────────────────────────────────────

    def is_recording(self) -> bool:
        with self._lock:
            return self._writer is not None

    def start_recording(
        self,
        *,
        task: str,
        conversation_id: Optional[str] = None,
        automatic: bool = False,
        require_bridge_ready: bool = True,
        wait_ready_s: float = 2.5,
    ) -> Dict[str, Any]:
        clean_task = str(task or "").strip()
        if not clean_task:
            raise RecorderError("必须填写固定任务文本 (task) 后才能开始录制", code="empty_task", http_status=400)

        if require_bridge_ready and (self.bridge is None or not self.bridge.enabled):
            raise RecorderError("RGBD 桥未启用", code="bridge_not_ready", http_status=503)

        # Only the robot module owns the bridge. Hold the lifecycle lock
        # across prewarming to prevent a concurrent stop/start stealing its lease.
        with self._lock:
            if self._writer is not None or self._saving:
                raise RecorderError("已有录制或打包进行中", code="already_recording", http_status=409)
            if self.bridge is not None:
                self.bridge.set_recording_lease(True)
            try:
                if require_bridge_ready and not self.bridge.wait_stream_ready(timeout_s=wait_ready_s):
                    raise RecorderError("视觉/深度桥接尚未就绪", code="bridge_not_ready", http_status=503)
                if automatic:
                    # Avoid starting the physical transfer if either required
                    # firmware stream is already missing or stuck at the bridge.
                    snap = self._read_robot_kinematics_and_action(automatic=True)
                    clocks = snap["evidence"]
                    for key in JOINT_STREAMS:
                        sent, recv = clocks["bridge_ts_ns"], clocks["streams"][key]["recv_ns"]
                        if sent and recv and sent - recv > JOINT_STALE_NS:
                            raise RecorderError(f"/{key} 遥测已停滞", code="stale_joint_telemetry")
                self._telemetry_events = [] if automatic else None
                return self._begin_locked(clean_task, conversation_id)
            except Exception:
                if self._writer is not None:
                    self._discard_locked()
                elif self.bridge is not None:
                    self.bridge.set_recording_lease(False)
                raise

    def _begin_locked(self, clean_task: str, conversation_id: Optional[str]) -> Dict[str, Any]:
        meta = (self.bridge.get_metadata() or {}) if self.bridge is not None else {}
        self._action_seq = 0
        self._phase_counts = {"moving": 0, "settling": 0, "idle": 0}
        work_dir = self.tmp_dir / f"ep_{time.time_ns()}"
        writer = EpisodeBagWriter(
            work_dir=work_dir,
            output_dir=self.data_dir,
            task=clean_task,
            conversation_id=conversation_id,
            bridge_cameras_meta=meta.get("cameras") if isinstance(meta, dict) else None,
        )
        self._writer = writer
        if self.bridge is not None:
            self.bridge.set_pair_callback(self._on_camera_pair)
        self._ticker_stop.clear()
        self._ticker_thread = threading.Thread(
            target=self._action_states_15hz_loop,
            args=(writer,),
            name=f"recorder_15hz_{writer.episode_id}",
            daemon=True,
        )
        self._ticker_thread.start()
        LOG.info("Started VLA recording episode=%s task=%r conv=%s", writer.episode_id, clean_task, conversation_id)
        return {
            "state": "recording",
            "recording": writer.snapshot_progress(),
        }

    def save_recording(
        self,
        *,
        start_ns: Optional[int] = None,
        end_ns: Optional[int] = None,
        motion: Optional[dict] = None,
    ) -> Dict[str, Any]:
        """Use inclusive receiver-clock bounds. Both are optional for manual recording."""
        if (start_ns is not None or end_ns is not None) and not (
            type(start_ns) is int and type(end_ns) is int and 0 < start_ns < end_ns <= time.time_ns()
        ):
            raise RecorderError("起止时间需为已发生的 Unix 纳秒时间且起点早于终点", code="invalid_window")
        with self._lock:
            writer = self._writer
            if writer is None:
                raise RecorderError("当前没有正在进行的录制", code="not_recording", http_status=409)
            if self.bridge is not None:
                self.bridge.set_pair_callback(None)
            self._ticker_stop.set()
            ticker = self._ticker_thread
            self._ticker_thread = None
            self._writer = None
            self._saving = True

        try:
            if ticker is not None and ticker.is_alive():
                ticker.join(timeout=3.0)
            if self.bridge is not None:
                self.bridge.set_recording_lease(False)
            return self._finalize(writer, start_ns, end_ns, motion)
        finally:
            with self._lock:
                self._saving = False

    def _finalize(
        self,
        writer: EpisodeBagWriter,
        start_ns: Optional[int],
        end_ns: Optional[int],
        motion: Optional[dict],
    ) -> Dict[str, Any]:
        # Refresh latest camera intrinsics/extrinsics right before writing manifest.json.
        meta = self.bridge.get_metadata() if self.bridge is not None else None
        if isinstance(meta, dict) and isinstance(meta.get("cameras"), dict):
            writer.update_bridge_cameras_meta(meta["cameras"])

        try:
            if self._telemetry_events is not None:
                if start_ns is None or end_ns is None or not motion or motion.get("arm") not in ("left", "right"):
                    raise RecorderError("自动采集缺少动作区间或执行臂", code="missing_motion")
                report = _telemetry_report(self._telemetry_events, start_ns, end_ns, motion["arm"])
                motion = dict(motion, telemetry=report)
            zip_path, manifest = writer.save(start_ns=start_ns, end_ns=end_ns, motion=motion, keep_db=True)
            validation = validate_record_zip(zip_path, source_db=writer.db_path)
        finally:
            self._telemetry_events = None
            writer.discard()
        size_bytes = zip_path.stat().st_size

        record_entry = {
            "filename": zip_path.name,
            "episode_id": manifest["episode_id"],
            "task": manifest["task"],
            "conversation_id": manifest.get("conversation_id"),
            "saved_at": time.time(),
            "duration_s": round(manifest["duration_ns"] / 1e9, 2),
            "size_bytes": size_bytes,
            "total_written": manifest["total_written"],
            "total_dropped": manifest["total_dropped"],
            "started_at_ns": manifest["started_at_ns"],
            "ended_at_ns": manifest["ended_at_ns"],
            "phase_counts": manifest["phase_counts"],
            "motion": manifest.get("motion"),
            "validation_passed": bool(validation["passed"]),
            "validation_errors": list(validation.get("errors") or []),
            "download_url": f"/api/recorder/records/{zip_path.name}",
        }
        with self._lock:
            self._index[zip_path.name] = record_entry
            self._save_index()
            self._last_saved = record_entry

        LOG.info(
            "Saved VLA record %s (%.2fs, %.2f MB, passed=%s, errors=%d)",
            zip_path.name,
            record_entry["duration_s"],
            size_bytes / (1024 * 1024),
            validation["passed"],
            len(validation["errors"]),
        )
        return {
            "state": "saved",
            "record": record_entry,
            "validation": validation,
        }

    def _discard_locked(self) -> Dict[str, Any]:
        writer = self._writer
        if writer is None:
            raise RecorderError("当前没有正在进行的录制", code="not_recording", http_status=409)
        if self.bridge is not None:
            self.bridge.set_pair_callback(None)
        self._ticker_stop.set()
        ticker = self._ticker_thread
        self._ticker_thread = None
        self._writer = None
        episode_id = writer.episode_id
        if ticker is not None and ticker.is_alive():
            ticker.join(timeout=3.0)
        if self.bridge is not None:
            self.bridge.set_recording_lease(False)
        self._telemetry_events = None
        writer.discard()
        LOG.info("Discarded VLA recording episode=%s", episode_id)
        return {"state": "discarded", "episode_id": episode_id}

    def discard_recording(self) -> Dict[str, Any]:
        with self._lock:
            return self._discard_locked()

    # ── Archive Management & Self-Check ───────────────────────────────────────

    def _safe_record_path(self, filename: str) -> Path:
        clean = str(filename or "").strip()
        if not SAFE_RECORD_RE.match(clean):
            raise RecorderError("非法的录包文件名", code="invalid_filename", http_status=400)
        path = (self.data_dir / clean).resolve()
        if path.parent != self.data_dir.resolve() or not path.is_file():
            raise RecorderError("未找到该录包文件", code="not_found", http_status=404)
        return path

    def list_records(self) -> List[Dict[str, Any]]:
        self.data_dir.mkdir(parents=True, exist_ok=True)
        files = sorted(
            (p for p in self.data_dir.glob("record-*.zip") if p.is_file()),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        out: List[Dict[str, Any]] = []
        with self._lock:
            for p in files:
                cached = self._index.get(p.name)
                if isinstance(cached, dict):
                    entry = dict(cached)
                    entry["size_bytes"] = p.stat().st_size
                    entry["download_url"] = f"/api/recorder/records/{p.name}"
                    out.append(entry)
                else:
                    meta = self._read_zip_summary(p)
                    self._index[p.name] = meta
                    out.append(dict(meta))
            present = {p.name for p in files}
            for stale in [k for k in self._index if k not in present]:
                self._index.pop(stale, None)
            self._save_index()
        return out

    @staticmethod
    def _read_zip_summary(zip_path: Path) -> Dict[str, Any]:
        stat = zip_path.stat()
        summary: Dict[str, Any] = {
            "filename": zip_path.name,
            "episode_id": zip_path.stem.replace("record-", "", 1),
            "task": "",
            "conversation_id": None,
            "saved_at": stat.st_mtime,
            "duration_s": 0.0,
            "size_bytes": stat.st_size,
            "total_written": 0,
            "total_dropped": 0,
            "validation_passed": None,
            "validation_errors": [],
            "download_url": f"/api/recorder/records/{zip_path.name}",
        }
        try:
            with zipfile.ZipFile(zip_path) as zf:
                m = json.loads(zf.read("manifest.json").decode("utf-8"))
                summary["episode_id"] = m.get("episode_id", summary["episode_id"])
                summary["task"] = m.get("task", "")
                summary["conversation_id"] = m.get("conversation_id")
                summary["duration_s"] = round(int(m.get("duration_ns") or 0) / 1e9, 2)
                summary["total_written"] = int(m.get("total_written") or 0)
                summary["total_dropped"] = int(m.get("total_dropped") or 0)
                summary.update({k: m.get(k) for k in ("started_at_ns", "ended_at_ns", "phase_counts", "motion")})
        except Exception:
            pass
        return summary

    def get_record_path(self, filename: str) -> Path:
        return self._safe_record_path(filename)

    def validate_record(self, filename: str) -> Dict[str, Any]:
        path = self._safe_record_path(filename)
        report = validate_record_zip(path)
        with self._lock:
            entry = self._index.get(path.name) or self._read_zip_summary(path)
            entry["validation_passed"] = bool(report["passed"])
            entry["validation_errors"] = list(report.get("errors") or [])
            self._index[path.name] = entry
            self._save_index()
        return report

    def delete_record(self, filename: str) -> Dict[str, Any]:
        path = self._safe_record_path(filename)
        path.unlink()
        with self._lock:
            self._index.pop(path.name, None)
            if self._last_saved and self._last_saved.get("filename") == path.name:
                self._last_saved = None
            self._save_index()
        return {"deleted": True, "filename": path.name}

    def get_depth_preview_png(self, camera: str) -> bytes:
        cam = str(camera or "").strip().lower()
        aliases = {"top": "head", "left": "left_wrist", "right": "right_wrist"}
        cam = aliases.get(cam, cam)
        if cam not in CAMERA_TOPIC_MAP:
            raise RecorderError(f"不支持的深度相机: {camera}", code="invalid_camera", http_status=400)
        if self.bridge is None:
            raise RecorderError("RGBD 桥未启用", code="bridge_not_ready", http_status=503)
        self.bridge.touch_monitor_lease(15.0)
        depth_zlib = self.bridge.get_latest_depth_zlib(cam, max_age_s=5.0)
        if depth_zlib is None:
            raise RecorderError(f"尚未收到 {cam} 深度帧", code="depth_unavailable", http_status=503)
        return render_depth_preview_png(depth_zlib)

    def status(self, *, monitor: bool = False) -> Dict[str, Any]:
        if monitor and self.bridge is not None:
            self.bridge.touch_monitor_lease(15.0)
        controller = self.controller
        action_snap = (
            controller.get_action_state_snapshot()
            if controller is not None and hasattr(controller, "get_action_state_snapshot")
            else None
        )
        with self._lock:
            rec_prog = self._writer.snapshot_progress() if self._writer is not None else None
            phase_counts = dict(self._phase_counts) if self._writer is not None else None
            last_saved = dict(self._last_saved) if self._last_saved is not None else None
        count = sum(1 for p in self.data_dir.glob("record-*.zip") if p.is_file())
        bridge_status = self.bridge.status() if self.bridge is not None else {"enabled": False, "connected": False}
        return {
            "state": "recording" if rec_prog is not None else "saving" if self._saving else "idle",
            "target_hz": TARGET_HZ,
            "data_dir": str(self.data_dir),
            "bridge": bridge_status,
            "motion": {
                "motion_active": bool(action_snap["motion_active"]) if action_snap else False,
                "phase": action_snap["phase"] if action_snap else "idle",
                "action_source": action_snap["action_source"] if action_snap else "idle",
            },
            "recording": rec_prog,
            "phase_counts": phase_counts,
            "last_saved": last_saved,
            "records_count": count,
        }
